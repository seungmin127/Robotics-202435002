/**
 * PCB Robot - micro-ROS 통합 펌웨어 (최종 프로젝트 초안)
 *
 *   MCU 역할
 *     /scan  (sensor_msgs/LaserScan)   publish  ~10 Hz  (LiDAR 1회전마다)
 *     /odom  (nav_msgs/Odometry)       publish   20 Hz  (4개 Encoder 기반)
 *     /cmd_vel (geometry_msgs/Twist)   subscribe        -> v_l, v_r -> PWM 모터 제어
 *
 *   PC 역할 (final_project 패키지)
 *     robot_state_publisher (Static TF), odom_dynamic_tf (/odom -> TF), AMCL/SLAM, Nav2
 *
 *   RTOS Task 구성
 *     micro_ros_task  core0  prio5  : micro-ROS 초기화, 시간 동기화, executor, 모든 publish
 *     lidar_task      core1  prio6  : UART2 LiDAR packet 파싱 -> 1회전 완료 시 scan buffer 교체
 *     odom_task       core1  prio5  : 50 Hz, Encoder count -> x, y, yaw, v, w 적분
 *     motor_task      core1  prio4  : 50 Hz, cmd_vel -> 좌/우 바퀴 목표속도 -> PWM (+P 보정, timeout 정지)
 *     encoder ISR (Task 아님)       : A/B 상 edge 마다 4x quadrature count
 *
 *   ※ micro-ROS(rcl) API 는 thread-safe 가 아니므로 rcl_publish 는 micro_ros_task 한 곳에서만 호출하고,
 *     다른 Task 와는 Mutex 로 보호되는 공유 변수로만 데이터를 주고받는다.
 *
 *   ※ 빌드/실기 테스트 전 초안. [CALIB] 표시된 상수는 실제 로봇에서 반드시 확인할 것.
 */

#include <cmath>
#include <cstdint>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp32_serial_transport.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/ledc.h"

#include <uros_network_interfaces.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/laser_scan.h>

#include <rmw_microros/rmw_microros.h>


namespace
{

// ───────────────────────────── GPIO (수업가이드 G) ─────────────────────────────
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

#define FR_ENC_A 35
#define FR_ENC_B 34
#define FL_ENC_A 4
#define FL_ENC_B 14
#define RR_ENC_A 33
#define RR_ENC_B 32
#define RL_ENC_A 18
#define RL_ENC_B 13

#define LIDAR_RX 16


constexpr char TAG[] = "pcb_robot";
constexpr size_t ROS_DOMAIN_ID = 49;                  // 본인 Domain ID 로 변경


// ───────────────────────────── 로봇 치수 (수업가이드 H) ─────────────────────────
constexpr float WHEEL_RADIUS = 0.0325f;              // R = 3.25 cm
constexpr float WHEEL_BASE   = 0.145f;               // L = 14.5 cm  [CALIB] 4륜 skid-steer 라 실제 유효값은 더 클 수 있음
constexpr int   PULSE_PER_REV = 2083;
constexpr int   COUNT_PER_REV = PULSE_PER_REV * 4;   // 4x quadrature
constexpr float METER_PER_COUNT =
    2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS / COUNT_PER_REV;

// 바퀴를 앞으로 밀었을 때 count 가 감소하는 바퀴는 -1 로  [CALIB]
constexpr int ENC_SIGN_FL = +1;
constexpr int ENC_SIGN_RL = +1;
constexpr int ENC_SIGN_FR = -1;
constexpr int ENC_SIGN_RR = -1;


// ───────────────────────────── 모터 / 제어 ─────────────────────────────────────
constexpr int   MOTOR_MAX_PWM = 200;                 // 0 ~ 255
constexpr int   MOTOR_MIN_PWM = 60;                  // 이보다 작으면 안 굴러감 (deadzone) [CALIB]
constexpr float MAX_WHEEL_SPEED = 0.40f;             // PWM 255 일 때 바퀴 선속도 (m/s) [CALIB]
constexpr float KP_WHEEL = 150.0f;                   // 속도 오차(m/s) -> PWM 보정 [CALIB]
constexpr int64_t CMD_TIMEOUT_US = 500000;           // 0.5 s 동안 cmd_vel 없으면 정지

constexpr ledc_mode_t      LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t     LEDC_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t LEDC_RES = LEDC_TIMER_8_BIT;
constexpr uint32_t         LEDC_FREQ = 5000;

constexpr ledc_channel_t FR_IN1_CH = LEDC_CHANNEL_0;
constexpr ledc_channel_t FR_IN2_CH = LEDC_CHANNEL_1;
constexpr ledc_channel_t FL_IN1_CH = LEDC_CHANNEL_2;
constexpr ledc_channel_t FL_IN2_CH = LEDC_CHANNEL_3;
constexpr ledc_channel_t RR_IN1_CH = LEDC_CHANNEL_4;
constexpr ledc_channel_t RR_IN2_CH = LEDC_CHANNEL_5;
constexpr ledc_channel_t RL_IN1_CH = LEDC_CHANNEL_6;
constexpr ledc_channel_t RL_IN2_CH = LEDC_CHANNEL_7;


// ───────────────────────────── LiDAR ───────────────────────────────────────────
constexpr uart_port_t LIDAR_UART = UART_NUM_2;
size_t uros_uart_port = UART_NUM_0;                 // micro-ROS 시리얼 (USB)
constexpr int  LIDAR_BAUD = 230400;
constexpr int  SCAN_SIZE = 360;                      // 1도 간격
constexpr float RANGE_MIN = 0.02f;
constexpr float RANGE_MAX = 12.0f;


// ───────────────────────────── Task 주기 ───────────────────────────────────────
constexpr int ODOM_PERIOD_MS = 20;                   // 50 Hz 적분
constexpr int MOTOR_PERIOD_MS = 20;                  // 50 Hz 제어
constexpr int ODOM_PUB_PERIOD_MS = 50;               // 20 Hz publish


// ═════════════════════════════ 공유 데이터 (Task 간) ═══════════════════════════

// Encoder (ISR <-> odom_task)
struct Encoder {
    gpio_num_t a;
    gpio_num_t b;
    volatile int32_t count;
    volatile uint8_t prev;
};

Encoder enc_fl = {static_cast<gpio_num_t>(FL_ENC_A), static_cast<gpio_num_t>(FL_ENC_B), 0, 0};
Encoder enc_rl = {static_cast<gpio_num_t>(RL_ENC_A), static_cast<gpio_num_t>(RL_ENC_B), 0, 0};
Encoder enc_fr = {static_cast<gpio_num_t>(FR_ENC_A), static_cast<gpio_num_t>(FR_ENC_B), 0, 0};
Encoder enc_rr = {static_cast<gpio_num_t>(RR_ENC_A), static_cast<gpio_num_t>(RR_ENC_B), 0, 0};

portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;

const int8_t transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// Odometry 상태 (odom_task -> micro_ros_task, motor_task)
struct OdomState {
    float x, y, yaw;      // map 이 아니라 odom 기준
    float v, w;           // 로봇 선속도 / 각속도
    float v_left, v_right;// 측정된 좌/우 바퀴 속도 (motor_task 피드백용)
};
OdomState odom_state = {};
SemaphoreHandle_t odom_mutex;

// cmd_vel (micro_ros_task callback -> motor_task)
struct Command {
    float v, w;
    int64_t stamp_us;
};
Command command = {};
SemaphoreHandle_t cmd_mutex;

// LaserScan (lidar_task -> micro_ros_task)
float scan_shared[SCAN_SIZE];                        // 완성된 1회전 (m)
volatile bool scan_ready = false;
SemaphoreHandle_t scan_mutex;


// ═════════════════════════════ micro-ROS 객체 ═════════════════════════════════
rcl_publisher_t scan_pub;
rcl_publisher_t odom_pub;
rcl_subscription_t cmd_sub;

sensor_msgs__msg__LaserScan scan_msg;
nav_msgs__msg__Odometry odom_msg;
geometry_msgs__msg__Twist cmd_msg;

float scan_ranges_buf[SCAN_SIZE];                    // scan_msg.ranges 가 가리키는 정적 메모리
char scan_frame[] = "base_scan";
char odom_frame[] = "odom";
char base_frame[] = "base_footprint";


#define RCCHECK(fn)                                                   \
    do {                                                              \
        rcl_ret_t rc = (fn);                                          \
        if (rc != RCL_RET_OK) {                                       \
            ESP_LOGE(TAG, "RCCHECK failed line %d: %d (%s)", __LINE__, (int)rc, rcl_get_error_string().str); \
            vTaskDelete(nullptr);                                     \
        }                                                             \
    } while (0)

// 발행 실패를 1초에 한 번만 로그로 남김 (진단용)
#define RCSOFTCHECK(fn)                                               \
    do {                                                              \
        rcl_ret_t rc = (fn);                                          \
        static int ok_n = 0, fail_n = 0;                              \
        static int64_t last_us = 0;                                   \
        if (rc == RCL_RET_OK) ok_n++; else { fail_n++; rcl_reset_error(); } \
        int64_t now_us = esp_timer_get_time();                        \
        if (now_us - last_us > 2000000) {                             \
            ESP_LOGI(TAG, "line %d publish ok=%d fail=%d", __LINE__, ok_n, fail_n); \
            ok_n = fail_n = 0; last_us = now_us;                      \
        }                                                             \
    } while (0)


// ═════════════════════════════ Encoder ════════════════════════════════════════

void IRAM_ATTR encoder_isr(void *arg)
{
    Encoder *e = static_cast<Encoder *>(arg);

    uint8_t cur = static_cast<uint8_t>((gpio_get_level(e->a) << 1) | gpio_get_level(e->b));

    portENTER_CRITICAL_ISR(&encoder_mux);
    e->count += transition_table[(e->prev << 2) | cur];
    e->prev = cur;
    portEXIT_CRITICAL_ISR(&encoder_mux);
}

void encoder_init()
{
    Encoder *encoders[] = {&enc_fl, &enc_rl, &enc_fr, &enc_rr};

    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    for (Encoder *e : encoders) {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = (1ULL << e->a) | (1ULL << e->b);
        cfg.mode = GPIO_MODE_INPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;        // GPIO 34/35 는 내부 pull-up 없음
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_ANYEDGE;
        ESP_ERROR_CHECK(gpio_config(&cfg));

        e->prev = static_cast<uint8_t>((gpio_get_level(e->a) << 1) | gpio_get_level(e->b));

        ESP_ERROR_CHECK(gpio_isr_handler_add(e->a, encoder_isr, e));
        ESP_ERROR_CHECK(gpio_isr_handler_add(e->b, encoder_isr, e));
    }
}


// ═════════════════════════════ Motor ══════════════════════════════════════════

void set_pwm(ledc_channel_t ch, uint32_t duty)
{
    if (duty > 255) duty = 255;
    ledc_set_duty(LEDC_MODE, ch, duty);
    ledc_update_duty(LEDC_MODE, ch);
}

void set_motor(ledc_channel_t in1, ledc_channel_t in2, int pwm)
{
    if (pwm > 0) {
        set_pwm(in2, 0);
        set_pwm(in1, static_cast<uint32_t>(pwm));
    } else if (pwm < 0) {
        set_pwm(in1, 0);
        set_pwm(in2, static_cast<uint32_t>(-pwm));
    } else {
        set_pwm(in1, 0);
        set_pwm(in2, 0);
    }
}

void drive(int left_pwm, int right_pwm)
{
    set_motor(FL_IN1_CH, FL_IN2_CH, left_pwm);
    set_motor(RL_IN1_CH, RL_IN2_CH, left_pwm);
    set_motor(FR_IN1_CH, FR_IN2_CH, right_pwm);
    set_motor(RR_IN1_CH, RR_IN2_CH, right_pwm);
}

void motor_init()
{
    ledc_timer_config_t t = {};
    t.speed_mode = LEDC_MODE;
    t.timer_num = LEDC_TIMER;
    t.duty_resolution = LEDC_RES;
    t.freq_hz = LEDC_FREQ;
    t.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    struct { int gpio; ledc_channel_t ch; } chs[] = {
        {FR_IN1, FR_IN1_CH}, {FR_IN2, FR_IN2_CH}, {FL_IN1, FL_IN1_CH}, {FL_IN2, FL_IN2_CH},
        {RR_IN1, RR_IN1_CH}, {RR_IN2, RR_IN2_CH}, {RL_IN1, RL_IN1_CH}, {RL_IN2, RL_IN2_CH},
    };

    for (auto &m : chs) {
        ledc_channel_config_t c = {};
        c.gpio_num = m.gpio;
        c.speed_mode = LEDC_MODE;
        c.channel = m.ch;
        c.intr_type = LEDC_INTR_DISABLE;
        c.timer_sel = LEDC_TIMER;
        c.duty = 0;
        c.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
    drive(0, 0);
}

// 목표 바퀴 속도(m/s) + 측정 속도 -> PWM (feed-forward + P 보정 + deadzone 보상)
int wheel_pwm(float target, float measured)
{
    if (std::fabs(target) < 0.005f) {
        return 0;
    }

    float pwm = target / MAX_WHEEL_SPEED * 255.0f + KP_WHEEL * (target - measured);

    // deadzone: 정지 마찰을 이길 최소 PWM 보장 (방향은 target 기준)
    if (target > 0 && pwm < MOTOR_MIN_PWM) pwm = MOTOR_MIN_PWM;
    if (target < 0 && pwm > -MOTOR_MIN_PWM) pwm = -MOTOR_MIN_PWM;

    if (pwm > MOTOR_MAX_PWM) pwm = MOTOR_MAX_PWM;
    if (pwm < -MOTOR_MAX_PWM) pwm = -MOTOR_MAX_PWM;

    return static_cast<int>(pwm);
}


// ═════════════════════════════ LiDAR (LD06 계열, 47 byte packet) ══════════════

uint8_t packet[47];
uint16_t scan_work_mm[SCAN_SIZE];                    // 현재 회전 중인 scan (lidar_task 전용)
float prev_angle = -1.0f;

void lidar_uart_init()
{
    uart_config_t c = {};
    c.baud_rate = LIDAR_BAUD;
    c.data_bits = UART_DATA_8_BITS;
    c.parity = UART_PARITY_DISABLE;
    c.stop_bits = UART_STOP_BITS_1;
    c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    c.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 2048, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &c));
    ESP_ERROR_CHECK(uart_set_pin(LIDAR_UART, UART_PIN_NO_CHANGE, LIDAR_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

inline uint16_t u16(uint8_t lo, uint8_t hi) { return static_cast<uint16_t>(lo | (hi << 8)); }

bool read_exact(uint8_t *buf, size_t len)
{
    size_t got = 0;
    while (got < len) {
        int n = uart_read_bytes(LIDAR_UART, buf + got, len - got, pdMS_TO_TICKS(20));
        if (n <= 0) return false;
        got += static_cast<size_t>(n);
    }
    return true;
}

bool read_lidar_packet()
{
    uint8_t b;
    while (true) {
        if (uart_read_bytes(LIDAR_UART, &b, 1, pdMS_TO_TICKS(20)) != 1) return false;
        if (b != 0x54) continue;
        uint8_t b2;
        if (!read_exact(&b2, 1)) return false;
        if (b2 != 0x2C) continue;
        packet[0] = 0x54;
        packet[1] = 0x2C;
        return read_exact(&packet[2], 45);
    }
}

// 1회전 완료: 작업 buffer -> 공유 buffer (m 단위) 로 넘기고 작업 buffer 초기화
void commit_scan()
{
    if (xSemaphoreTake(scan_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        for (int i = 0; i < SCAN_SIZE; i++) {
            float r = scan_work_mm[i] / 1000.0f;
            scan_shared[i] = (r >= RANGE_MIN && r <= RANGE_MAX) ? r : INFINITY;
        }
        scan_ready = true;
        xSemaphoreGive(scan_mutex);
    }
    memset(scan_work_mm, 0, sizeof(scan_work_mm));
}

void process_packet()
{
    float start = u16(packet[4], packet[5]) / 100.0f;
    float end = u16(packet[42], packet[43]) / 100.0f;
    if (end < start) end += 360.0f;
    float step = (end - start) / 11.0f;

    for (int i = 0; i < 12; i++) {
        int idx = 6 + i * 3;
        uint16_t dist = u16(packet[idx], packet[idx + 1]);

        float angle = start + step * i;
        if (angle >= 360.0f) angle -= 360.0f;

        // 359 -> 0 도로 넘어가는 순간 = 1회전 완료
        if (prev_angle > 300.0f && angle < 60.0f) {
            commit_scan();
        }
        prev_angle = angle;

        // ── LiDAR 각도 -> ROS 각도 변환 ──
        // 샘플 코드 기준: LiDAR 180도 = 로봇 정면, 90도 = 왼쪽, 270도 = 오른쪽 (시계방향 증가)
        // ROS LaserScan: 0 rad = 정면(+x), 반시계 증가 (+90도 = 왼쪽)
        //   => ros_deg = 180 - lidar_deg  (회전 + 방향 반전)
        int lidar_deg = static_cast<int>(angle + 0.5f) % 360;
        int ros_deg = (180 - lidar_deg + 360) % 360;

        if (dist > 0) {
            scan_work_mm[ros_deg] = dist;
        }
    }
}


// ═════════════════════════════ Tasks ═════════════════════════════════════════

/** LiDAR Task: UART 수신이 끊기지 않도록 가장 높은 우선순위. publish 는 하지 않음. */
void lidar_task(void *)
{
    lidar_uart_init();
    while (true) {
        if (read_lidar_packet()) {
            process_packet();
        }
        // read_lidar_packet 안의 uart_read_bytes 가 block 되므로 별도 delay 불필요
    }
}

/** Odometry Task: 50 Hz 로 Encoder 변화량 -> Differential Drive 기구학 적분 */
void odom_task(void *)
{
    int32_t prev[4] = {0, 0, 0, 0};
    float x = 0, y = 0, yaw = 0;
    const float dt = ODOM_PERIOD_MS / 1000.0f;
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ODOM_PERIOD_MS));

        int32_t c[4];
        portENTER_CRITICAL(&encoder_mux);
        c[0] = enc_fl.count;
        c[1] = enc_rl.count;
        c[2] = enc_fr.count;
        c[3] = enc_rr.count;
        portEXIT_CRITICAL(&encoder_mux);

        // 바퀴별 이동거리 (m)
        float d_fl = ENC_SIGN_FL * (c[0] - prev[0]) * METER_PER_COUNT;
        float d_rl = ENC_SIGN_RL * (c[1] - prev[1]) * METER_PER_COUNT;
        float d_fr = ENC_SIGN_FR * (c[2] - prev[2]) * METER_PER_COUNT;
        float d_rr = ENC_SIGN_RR * (c[3] - prev[3]) * METER_PER_COUNT;
        for (int i = 0; i < 4; i++) prev[i] = c[i];

        // 같은 쪽 앞/뒤 바퀴 평균 -> 좌/우
        float d_left = 0.5f * (d_fl + d_rl);
        float d_right = 0.5f * (d_fr + d_rr);

        // Differential drive 기구학
        float ds = 0.5f * (d_left + d_right);
        float dtheta = (d_right - d_left) / WHEEL_BASE;

        // 중간 각도(midpoint)로 적분 -> 회전하면서 직진할 때 오차 감소
        x += ds * cosf(yaw + 0.5f * dtheta);
        y += ds * sinf(yaw + 0.5f * dtheta);
        yaw += dtheta;
        yaw = atan2f(sinf(yaw), cosf(yaw));            // -pi ~ pi 정규화

        if (xSemaphoreTake(odom_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            odom_state.x = x;
            odom_state.y = y;
            odom_state.yaw = yaw;
            odom_state.v = ds / dt;
            odom_state.w = dtheta / dt;
            odom_state.v_left = d_left / dt;
            odom_state.v_right = d_right / dt;
            xSemaphoreGive(odom_mutex);
        }
    }
}

/** Motor Task: 50 Hz 로 cmd_vel -> 좌/우 목표 속도 -> PWM. cmd_vel 끊기면 정지. */
void motor_task(void *)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_PERIOD_MS));

        Command cmd = {};
        if (xSemaphoreTake(cmd_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            cmd = command;
            xSemaphoreGive(cmd_mutex);
        }

        // Safety: 일정 시간 cmd_vel 이 없으면 정지 (Wi-Fi 끊김, Nav2 종료 등)
        if (esp_timer_get_time() - cmd.stamp_us > CMD_TIMEOUT_US) {
            drive(0, 0);
            continue;
        }

        // 역기구학: (v, w) -> v_l, v_r
        float v_l = cmd.v - cmd.w * WHEEL_BASE * 0.5f;
        float v_r = cmd.v + cmd.w * WHEEL_BASE * 0.5f;

        float meas_l = 0, meas_r = 0;
        if (xSemaphoreTake(odom_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            meas_l = odom_state.v_left;
            meas_r = odom_state.v_right;
            xSemaphoreGive(odom_mutex);
        }

        drive(wheel_pwm(v_l, meas_l), wheel_pwm(v_r, meas_r));
    }
}

// ── micro-ROS callbacks (micro_ros_task 안에서 executor 가 호출) ──

void cmd_vel_callback(const void *msg_in)
{
    const auto *m = static_cast<const geometry_msgs__msg__Twist *>(msg_in);
    if (xSemaphoreTake(cmd_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        command.v = static_cast<float>(m->linear.x);
        command.w = static_cast<float>(m->angular.z);
        command.stamp_us = esp_timer_get_time();
        xSemaphoreGive(cmd_mutex);
    }
}

// Agent(PC) 와 동기화된 시간으로 header.stamp 채우기 -> TF 시간 불일치 방지
void fill_stamp(builtin_interfaces__msg__Time &stamp)
{
    int64_t ns = rmw_uros_epoch_nanos();
    stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
}

void odom_timer_callback(rcl_timer_t *timer, int64_t)
{
    if (timer == nullptr) return;

    OdomState s = {};
    if (xSemaphoreTake(odom_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        s = odom_state;
        xSemaphoreGive(odom_mutex);
    }

    fill_stamp(odom_msg.header.stamp);
    odom_msg.pose.pose.position.x = s.x;
    odom_msg.pose.pose.position.y = s.y;
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = sinf(s.yaw * 0.5f);   // yaw -> quaternion
    odom_msg.pose.pose.orientation.w = cosf(s.yaw * 0.5f);
    odom_msg.twist.twist.linear.x = s.v;
    odom_msg.twist.twist.angular.z = s.w;

    RCSOFTCHECK(rcl_publish(&odom_pub, &odom_msg, nullptr));
}

void publish_scan_if_ready()
{
    if (!scan_ready) return;

    if (xSemaphoreTake(scan_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        memcpy(scan_ranges_buf, scan_shared, sizeof(scan_ranges_buf));
        scan_ready = false;
        xSemaphoreGive(scan_mutex);
    } else {
        return;
    }

    fill_stamp(scan_msg.header.stamp);
    RCSOFTCHECK(rcl_publish(&scan_pub, &scan_msg, nullptr));
}

void init_messages()
{
    // LaserScan
    scan_msg.header.frame_id.data = scan_frame;
    scan_msg.header.frame_id.size = strlen(scan_frame);
    scan_msg.header.frame_id.capacity = sizeof(scan_frame);
    scan_msg.angle_min = 0.0f;
    scan_msg.angle_increment = 2.0f * static_cast<float>(M_PI) / SCAN_SIZE;
    scan_msg.angle_max = scan_msg.angle_increment * (SCAN_SIZE - 1);
    scan_msg.time_increment = 0.0f;
    scan_msg.scan_time = 0.1f;                       // LD06 약 10 Hz
    scan_msg.range_min = RANGE_MIN;
    scan_msg.range_max = RANGE_MAX;
    scan_msg.ranges.data = scan_ranges_buf;          // micro-ROS 는 동적할당 X -> 정적 buffer 연결
    scan_msg.ranges.size = SCAN_SIZE;
    scan_msg.ranges.capacity = SCAN_SIZE;
    scan_msg.intensities.data = nullptr;             // 메시지 크기 줄이기 위해 생략
    scan_msg.intensities.size = 0;
    scan_msg.intensities.capacity = 0;

    // Odometry
    odom_msg.header.frame_id.data = odom_frame;
    odom_msg.header.frame_id.size = strlen(odom_frame);
    odom_msg.header.frame_id.capacity = sizeof(odom_frame);
    odom_msg.child_frame_id.data = base_frame;
    odom_msg.child_frame_id.size = strlen(base_frame);
    odom_msg.child_frame_id.capacity = sizeof(base_frame);
    // 대각 공분산 (x, y, yaw / vx, wz)
    odom_msg.pose.covariance[0] = 0.01;
    odom_msg.pose.covariance[7] = 0.01;
    odom_msg.pose.covariance[35] = 0.05;
    odom_msg.twist.covariance[0] = 0.01;
    odom_msg.twist.covariance[35] = 0.05;
}

/** micro-ROS Task: 통신 전담. 모든 rcl 호출은 이 Task 안에서만. */
void micro_ros_task(void *)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));


    rclc_support_t support;
    RCCHECK(rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator));

    // Agent(PC) 시간과 동기화 -> header.stamp 가 PC 시간과 맞아야 TF/AMCL 이 동작
    while (rmw_uros_sync_session(1000) != RMW_RET_OK) {
        ESP_LOGW(TAG, "time sync retry...");
    }

    // 핫스팟 지연 때문에 기본 1 s 로는 publisher 생성이 시간 초과됨
    RCCHECK(rmw_uros_set_context_entity_creation_session_timeout(
        rcl_context_get_rmw_context(&support.context), 5000));

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "pcb_robot_mcu", "", &support));

    ESP_LOGI(TAG, "create publisher...");
    RCCHECK(rclc_publisher_init_default(
        &scan_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));
    ESP_LOGI(TAG, "create publisher...");
    RCCHECK(rclc_publisher_init_default(
        &odom_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    // reliable 발행 시 ACK 를 기다리지 않음 (기본 1 s 대기 -> /scan /odom 이 수 Hz 로 떨어짐)
    rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&scan_pub), 100);  // 조각난 scan 은 0 이면 버려짐
    rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odom_pub), 0);
    RCCHECK(rclc_subscription_init_default(
        &cmd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

    rcl_timer_t odom_timer;
    RCCHECK(rclc_timer_init_default(
        &odom_timer, &support, RCL_MS_TO_NS(ODOM_PUB_PERIOD_MS), odom_timer_callback));

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));  // timer + sub
    RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &cmd_sub, &cmd_msg, cmd_vel_callback, ON_NEW_DATA));

    init_messages();
    ESP_LOGI(TAG, "micro-ROS ready: pub /scan /odom, sub /cmd_vel");

    int64_t last_sync_us = esp_timer_get_time();

    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        publish_scan_if_ready();

        // 시계 drift 보정: 30 s 마다 재동기화
        if (esp_timer_get_time() - last_sync_us > 30000000LL) {
            rmw_uros_sync_session(100);
            last_sync_us = esp_timer_get_time();
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

} // namespace


extern "C" void app_main(void)
{
    odom_mutex = xSemaphoreCreateMutex();
    cmd_mutex = xSemaphoreCreateMutex();
    scan_mutex = xSemaphoreCreateMutex();

    motor_init();      // 부팅 직후 모터 정지 상태 보장
    encoder_init();

    // micro-ROS 를 USB(UART0) 시리얼로 연결 (Wi-Fi 대신)
    esp_log_level_set("*", ESP_LOG_WARN);   // INFO 로그가 시리얼 프레임에 섞이지 않게
    rmw_uros_set_custom_transport(true, static_cast<void *>(&uros_uart_port),
        esp32_serial_open, esp32_serial_close, esp32_serial_write, esp32_serial_read);

    //                       함수            이름          스택   인자    우선순위 handle  코어
    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros", CONFIG_MICRO_ROS_APP_STACK, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(lidar_task,     "lidar",     4096, nullptr, 6, nullptr, 1);
    xTaskCreatePinnedToCore(odom_task,      "odom",      4096, nullptr, 5, nullptr, 1);
    xTaskCreatePinnedToCore(motor_task,     "motor",     4096, nullptr, 4, nullptr, 1);
}
