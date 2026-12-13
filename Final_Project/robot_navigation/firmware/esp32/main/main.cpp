/**
 * Final Project - ESP32 (micro-ROS) 저수준 제어 펌웨어
 *
 * 역할 (ROS2-MCU 파이프라인 중 MCU 쪽)
 *   - /cmd_vel   (geometry_msgs/Twist)        구독 -> 좌/우 모터 PWM
 *   - /encoder_counts (std_msgs/Int32MultiArray) 발행 -> [FL, FR, RL, RR] 누적 count
 *   - /scan      (sensor_msgs/LaserScan)       발행 -> frame_id "base_scan", ROS 각도 규칙(0 = 정면, 반시계 +)
 *
 * odom 계산과 odom -> base_footprint TF 는 PC의 odom_dynamic_tf.py 가 담당한다.
 *
 * RTOS 구성
 *   [ISR]           encoder_isr     A/B 핀 변화마다 count 증감 (4바퀴가 같은 ISR 공유)
 *   lidar_task      우선순위 7       UART2 패킷을 쉬지 않고 읽어 한 바퀴씩 ready[] 에 완성
 *   motor_task      우선순위 6       20ms 주기, 목표 속도 -> PWM, cmd_vel 타임아웃 시 정지
 *   micro_ros_task  우선순위 5       /cmd_vel 수신, 50ms 타이머로 /encoder_counts·/scan 발행
 */

#include <unistd.h>
#include <cmath>
#include <cstring>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"

#include <uros_network_interfaces.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <rosidl_runtime_c/string_functions.h>

#include <rmw_microros/rmw_microros.h>


namespace
{

// ============================================================================
// GPIO (수업가이드 G. PCB–ESP32 GPIO 구성)
// ============================================================================

// Motor
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

// Encoder
#define FR_ENC_A 35
#define FR_ENC_B 34
#define FL_ENC_A 4
#define FL_ENC_B 14
#define RR_ENC_A 33
#define RR_ENC_B 32
#define RL_ENC_A 18
#define RL_ENC_B 13

// LiDAR
#define LIDAR_RX 16


// ============================================================================
// 공통 설정
// ============================================================================

constexpr char TAG[] = "robot_mcu";
constexpr size_t ROS_DOMAIN_ID = 5;

// Task 우선순위: 데이터를 놓치면 안 되는 순서대로 높게
constexpr UBaseType_t LIDAR_TASK_PRIO = 7;
constexpr UBaseType_t MOTOR_TASK_PRIO = 6;
// micro_ros_task 는 CONFIG_MICRO_ROS_APP_TASK_PRIO (= 5)

constexpr uint32_t LIDAR_TASK_STACK = 4096;
constexpr uint32_t MOTOR_TASK_STACK = 3072;

constexpr unsigned int PUBLISH_PERIOD_MS = 50;   // 20 Hz
constexpr unsigned int MOTOR_PERIOD_MS = 20;     // 50 Hz

#define RCCHECK(fn)                           \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        if (rc != RCL_RET_OK) {               \
            ESP_LOGE(TAG, "RCCHECK failed: %s (line %d)", #fn, __LINE__); \
            vTaskDelete(nullptr);             \
        }                                     \
    } while (0)

#define RCSOFTCHECK(fn)                       \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        (void)rc;                             \
    } while (0)


// ============================================================================
// 1. Encoder (ISR)
// ============================================================================

struct Encoder {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    int8_t sign;                 // 전진 시 count 가 + 가 되도록 보정 (실측으로 확인)
    volatile int32_t count;
    volatile uint8_t prev_state;
};

// 순서: FL, FR, RL, RR  (/encoder_counts 배열 순서와 같다)
Encoder encoders[4] = {
    {static_cast<gpio_num_t>(FL_ENC_A), static_cast<gpio_num_t>(FL_ENC_B), +1, 0, 0},
    {static_cast<gpio_num_t>(FR_ENC_A), static_cast<gpio_num_t>(FR_ENC_B), -1, 0, 0},
    {static_cast<gpio_num_t>(RL_ENC_A), static_cast<gpio_num_t>(RL_ENC_B), +1, 0, 0},
    {static_cast<gpio_num_t>(RR_ENC_A), static_cast<gpio_num_t>(RR_ENC_B), -1, 0, 0},
};

portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;

// (이전 2bit << 2 | 현재 2bit) -> +1 / -1 / 0
const int8_t transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// 4바퀴가 같은 ISR 을 공유한다. argument 로 어느 바퀴인지 받는다.
void IRAM_ATTR encoder_isr(void *argument)
{
    Encoder *enc = static_cast<Encoder *>(argument);

    uint8_t current = static_cast<uint8_t>(
        (gpio_get_level(enc->pin_a) << 1) | gpio_get_level(enc->pin_b));
    uint8_t transition = static_cast<uint8_t>((enc->prev_state << 2) | current);

    portENTER_CRITICAL_ISR(&encoder_mux);
    enc->count += enc->sign * transition_table[transition];
    enc->prev_state = current;
    portEXIT_CRITICAL_ISR(&encoder_mux);
}

void encoder_init()
{
    gpio_config_t config = {};
    config.mode = GPIO_MODE_INPUT;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_ANYEDGE;

    // GPIO 34, 35 (FR): 입력 전용, 내부 풀업 없음 → PCB 외부 풀업 사용
    config.pin_bit_mask = (1ULL << FR_ENC_A) | (1ULL << FR_ENC_B);
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&config));

    // 나머지 엔코더 핀: 내부 풀업 사용 (떠 있는 핀의 노이즈 인터럽트 방지)
    config.pin_bit_mask = (1ULL << FL_ENC_A) | (1ULL << FL_ENC_B) |
                          (1ULL << RL_ENC_A) | (1ULL << RL_ENC_B) |
                          (1ULL << RR_ENC_A) | (1ULL << RR_ENC_B);
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&config));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    
    for (auto &enc : encoders) {
        enc.prev_state = static_cast<uint8_t>(
            (gpio_get_level(enc.pin_a) << 1) | gpio_get_level(enc.pin_b));
        ESP_ERROR_CHECK(gpio_isr_handler_add(enc.pin_a, encoder_isr, &enc));
        ESP_ERROR_CHECK(gpio_isr_handler_add(enc.pin_b, encoder_isr, &enc));
    }
}

// 4개 값을 같은 순간의 값으로 복사한다
void read_encoder_counts(int32_t out[4])
{
    portENTER_CRITICAL(&encoder_mux);
    for (int i = 0; i < 4; i++) {
        out[i] = encoders[i].count;
    }
    portEXIT_CRITICAL(&encoder_mux);
}


// ============================================================================
// 2. LiDAR (lidar_task) - 강사 lidar_check 샘플의 파싱 로직 기반
// ============================================================================

constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;

uint8_t packet[47];
float previous_angle = -1.0f;

uint16_t working[360] = {0};     // lidar_task 만 사용 (채우는 중인 한 바퀴)
uint16_t ready[360] = {0};       // 완성된 한 바퀴 (publish 용)
bool scan_ready = false;
SemaphoreHandle_t scan_mutex = nullptr;

uint16_t read_uint16(uint8_t low, uint8_t high)
{
    return static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
}

void lidar_uart_init()
{
    uart_config_t config = {};
    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 2048, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(LIDAR_UART, UART_PIN_NO_CHANGE, LIDAR_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

bool read_exact(uint8_t *buffer, size_t length)
{
    size_t received = 0;
    while (received < length) {
        int count = uart_read_bytes(LIDAR_UART, buffer + received,
                                    length - received, pdMS_TO_TICKS(20));
        if (count <= 0) {
            return false;
        }
        received += static_cast<size_t>(count);
    }
    return true;
}

// header 0x54 0x2C 를 찾아 47바이트 packet 하나를 읽는다
bool read_lidar_packet()
{
    uint8_t value;
    while (true) {
        if (uart_read_bytes(LIDAR_UART, &value, 1, pdMS_TO_TICKS(20)) != 1) {
            return false;
        }
        if (value != 0x54) {
            continue;
        }
        uint8_t second;
        if (!read_exact(&second, 1)) {
            return false;
        }
        if (second != 0x2C) {
            continue;
        }
        packet[0] = 0x54;
        packet[1] = 0x2C;
        return read_exact(&packet[2], 45);
    }
}

// packet 의 12개 측정점을 working[] 에 저장. 한 바퀴 완료(360 -> 0)이면 true
bool process_packet()
{
    float start_angle = read_uint16(packet[4], packet[5]) / 100.0f;
    float end_angle = read_uint16(packet[42], packet[43]) / 100.0f;
    if (end_angle < start_angle) {
        end_angle += 360.0f;
    }
    float angle_step = (end_angle - start_angle) / 11.0f;

    bool scan_complete = false;

    for (int i = 0; i < 12; i++) {
        int index = 6 + i * 3;
        uint16_t distance = read_uint16(packet[index], packet[index + 1]);

        float angle = start_angle + angle_step * i;
        if (angle >= 360.0f) {
            angle -= 360.0f;
        }
        if (previous_angle > 300.0f && angle < 60.0f) {
            scan_complete = true;
        }

        int degree = static_cast<int>(angle + 0.5f);
        if (degree >= 360) {
            degree = 0;
        }
        if (distance > 0) {
            working[degree] = distance;
        }
        previous_angle = angle;
    }
    return scan_complete;
}

// UART 를 쉬지 않고 읽는다. 네트워크(micro-ROS)가 늦어져도 UART 버퍼가 넘치지 않게 분리.
void lidar_task(void *argument)
{
    (void)argument;
    lidar_uart_init();

    while (true) {
        if (!read_lidar_packet()) {
            continue;                     // 데이터가 없으면 uart_read_bytes 가 대기하며 CPU 양보
        }
        if (process_packet()) {
            xSemaphoreTake(scan_mutex, portMAX_DELAY);
            memcpy(ready, working, sizeof(ready));
            scan_ready = true;
            xSemaphoreGive(scan_mutex);
            memset(working, 0, sizeof(working));   // 다음 바퀴는 새로 채운다
        }
    }
}


// ============================================================================
// 3. Motor (motor_task)
// ============================================================================

constexpr float MAX_LINEAR = 0.30f;      // m/s 에 해당하는 최대 명령
constexpr float MAX_ANGULAR = 1.00f;     // rad/s 에 해당하는 최대 명령
constexpr int MOTOR_MAX_PWM = 180;       // 0 ~ 255
constexpr int64_t CMD_TIMEOUT_US = 1000000;

constexpr ledc_mode_t MOTOR_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t MOTOR_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 5000;

constexpr ledc_channel_t FR_IN1_CH = LEDC_CHANNEL_0;
constexpr ledc_channel_t FR_IN2_CH = LEDC_CHANNEL_1;
constexpr ledc_channel_t FL_IN1_CH = LEDC_CHANNEL_2;
constexpr ledc_channel_t FL_IN2_CH = LEDC_CHANNEL_3;
constexpr ledc_channel_t RR_IN1_CH = LEDC_CHANNEL_4;
constexpr ledc_channel_t RR_IN2_CH = LEDC_CHANNEL_5;
constexpr ledc_channel_t RL_IN1_CH = LEDC_CHANNEL_6;
constexpr ledc_channel_t RL_IN2_CH = LEDC_CHANNEL_7;

// cmd_vel 콜백(micro_ros_task)이 쓰고 motor_task 가 읽는 공유 데이터
portMUX_TYPE cmd_mux = portMUX_INITIALIZER_UNLOCKED;
float target_linear = 0.0f;
float target_angular = 0.0f;
int64_t last_cmd_time_us = 0;

void set_pwm(ledc_channel_t channel, uint32_t duty)
{
    if (duty > 255) {
        duty = 255;
    }
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_LEDC_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_LEDC_MODE, channel));
}

void set_motor(ledc_channel_t in1, ledc_channel_t in2, int speed)
{
    set_pwm(in1, 0);
    set_pwm(in2, 0);
    if (speed > 0) {
        set_pwm(in1, static_cast<uint32_t>(speed));
    } else if (speed < 0) {
        set_pwm(in2, static_cast<uint32_t>(-speed));
    }
}

void drive(int left_speed, int right_speed)
{
    set_motor(FL_IN1_CH, FL_IN2_CH, left_speed);
    set_motor(RL_IN1_CH, RL_IN2_CH, left_speed);
    set_motor(FR_IN1_CH, FR_IN2_CH, right_speed);
    set_motor(RR_IN1_CH, RR_IN2_CH, right_speed);
}

void stop_motors()
{
    drive(0, 0);
}

void motor_init()
{
    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_config.freq_hz = MOTOR_PWM_FREQUENCY;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    struct MotorChannel {
        int gpio;
        ledc_channel_t channel;
    };
    const MotorChannel motor_channels[] = {
        {FR_IN1, FR_IN1_CH}, {FR_IN2, FR_IN2_CH},
        {FL_IN1, FL_IN1_CH}, {FL_IN2, FL_IN2_CH},
        {RR_IN1, RR_IN1_CH}, {RR_IN2, RR_IN2_CH},
        {RL_IN1, RL_IN1_CH}, {RL_IN2, RL_IN2_CH},
    };

    for (const auto &motor : motor_channels) {
        ledc_channel_config_t config = {};
        config.gpio_num = motor.gpio;
        config.speed_mode = MOTOR_LEDC_MODE;
        config.channel = motor.channel;
        config.intr_type = LEDC_INTR_DISABLE;
        config.timer_sel = MOTOR_LEDC_TIMER;
        config.duty = 0;
        config.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&config));
    }
}

float clamp_unit(float value)
{
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

// 주기적으로 목표 속도를 PWM 으로 바꾸고, 명령이 끊기면 정지한다.
// 네트워크가 멈춰도 이 Task 는 계속 돌기 때문에 타임아웃 정지가 보장된다.
void motor_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        float linear, angular;
        int64_t last_cmd;

        portENTER_CRITICAL(&cmd_mux);
        linear = target_linear;
        angular = target_angular;
        last_cmd = last_cmd_time_us;
        portEXIT_CRITICAL(&cmd_mux);

        if (esp_timer_get_time() - last_cmd > CMD_TIMEOUT_US) {
            stop_motors();
        } else {
            float l = clamp_unit(linear / MAX_LINEAR);
            float a = clamp_unit(angular / MAX_ANGULAR);

            // 차동 구동: 왼쪽 = 전진 - 회전, 오른쪽 = 전진 + 회전
            float left = l - a;
            float right = l + a;
            float max_value = std::fmax(1.0f, std::fmax(std::fabs(left), std::fabs(right)));
            left /= max_value;
            right /= max_value;

            drive(static_cast<int>(left * MOTOR_MAX_PWM),
                  static_cast<int>(right * MOTOR_MAX_PWM));
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_PERIOD_MS));
    }
}


// ============================================================================
// 4. micro-ROS (micro_ros_task)
// ============================================================================

rcl_subscription_t cmd_vel_subscriber;
geometry_msgs__msg__Twist cmd_vel_message;

rcl_publisher_t encoder_publisher;
std_msgs__msg__Int32MultiArray encoder_message;
int32_t encoder_buffer[4];

rcl_publisher_t scan_publisher;
sensor_msgs__msg__LaserScan scan_message;
float range_buffer[360];

// 콜백은 값만 저장한다. 실제 PWM 출력은 motor_task 가 한다.
void cmd_vel_callback(const void *msg_in)
{
    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msg_in);
    if (msg == nullptr) {
        return;
    }
    portENTER_CRITICAL(&cmd_mux);
    target_linear = static_cast<float>(msg->linear.x);
    target_angular = static_cast<float>(msg->angular.z);
    last_cmd_time_us = esp_timer_get_time();
    portEXIT_CRITICAL(&cmd_mux);
}

// PC 와 동기화된 현재 시각을 ROS header stamp 로
void fill_stamp(builtin_interfaces__msg__Time *stamp)
{
    int64_t ns = rmw_uros_epoch_nanos();
    stamp->sec = static_cast<int32_t>(ns / 1000000000LL);
    stamp->nanosec = static_cast<uint32_t>(ns % 1000000000LL);
}

void messages_init()
{
    // /encoder_counts : 배열 메모리를 직접 연결해야 한다
    encoder_message.data.data = encoder_buffer;
    encoder_message.data.size = 4;
    encoder_message.data.capacity = 4;
    encoder_message.layout.dim.data = nullptr;
    encoder_message.layout.dim.size = 0;
    encoder_message.layout.dim.capacity = 0;
    encoder_message.layout.data_offset = 0;

    // /scan
    rosidl_runtime_c__String__assign(&scan_message.header.frame_id, "base_scan");  // URDF link 이름
    scan_message.angle_min = 0.0f;
    scan_message.angle_max = static_cast<float>(2.0 * M_PI * 359.0 / 360.0);
    scan_message.angle_increment = static_cast<float>(2.0 * M_PI / 360.0);
    scan_message.time_increment = 0.0f;
    scan_message.scan_time = 0.0f;
    scan_message.range_min = 0.05f;
    scan_message.range_max = 12.0f;
    scan_message.ranges.data = range_buffer;
    scan_message.ranges.size = 360;
    scan_message.ranges.capacity = 360;
    scan_message.intensities.data = nullptr;
    scan_message.intensities.size = 0;
    scan_message.intensities.capacity = 0;
}

void publish_encoders()
{
    read_encoder_counts(encoder_buffer);
    RCSOFTCHECK(rcl_publish(&encoder_publisher, &encoder_message, nullptr));
}

void publish_scan_if_ready()
{
    xSemaphoreTake(scan_mutex, portMAX_DELAY);
    if (!scan_ready) {
        xSemaphoreGive(scan_mutex);
        return;
    }
    // LiDAR: 정면 180°, 시계 방향 증가  ->  ROS: 정면 0°, 반시계 방향 증가
    for (int i = 0; i < 360; i++) {
        int a = (180 - i + 360) % 360;
        range_buffer[i] = (ready[a] > 0) ? ready[a] / 1000.0f : INFINITY;   // mm -> m, 측정 없음 = inf
    }
    scan_ready = false;
    xSemaphoreGive(scan_mutex);

    fill_stamp(&scan_message.header.stamp);
    RCSOFTCHECK(rcl_publish(&scan_publisher, &scan_message, nullptr));
}

void publish_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (timer == nullptr) {
        return;
    }
    publish_encoders();
    publish_scan_if_ready();
}

void micro_ros_task(void *argument)
{
    (void)argument;

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(
        CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));
#endif

    rclc_support_t support;
    RCCHECK(rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator));

    // PC(Agent) 시각과 동기화: header.stamp 가 PC 시간 기준이 되어야 TF 를 찾을 수 있다
    if (rmw_uros_sync_session(1000) != RMW_RET_OK) {
        ESP_LOGW(TAG, "time sync failed");
    }

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "robot_mcu", "", &support));

    RCCHECK(rclc_subscription_init_default(
        &cmd_vel_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

    RCCHECK(rclc_publisher_init_default(
        &encoder_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray), "encoder_counts"));

    RCCHECK(rclc_publisher_init_default(
        &scan_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));

    messages_init();

    rcl_timer_t publish_timer;
    RCCHECK(rclc_timer_init_default(
        &publish_timer, &support, RCL_MS_TO_NS(PUBLISH_PERIOD_MS), publish_timer_callback));

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));   // subscription 1 + timer 1
    RCCHECK(rclc_executor_add_subscription(
        &executor, &cmd_vel_subscriber, &cmd_vel_message, cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &publish_timer));

    ESP_LOGI(TAG, "micro-ROS ready: sub /cmd_vel, pub /encoder_counts /scan");

    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

} // namespace


extern "C" void app_main(void)
{
    motor_init();
    stop_motors();
    encoder_init();

    scan_mutex = xSemaphoreCreateMutex();

    // 하드웨어 Task 는 네트워크 연결 전에 시작한다 (연결이 늦어도 모터는 정지 상태 유지, LiDAR 는 계속 수신)
    xTaskCreate(motor_task, "motor_task", MOTOR_TASK_STACK, nullptr, MOTOR_TASK_PRIO, nullptr);
    xTaskCreate(lidar_task, "lidar_task", LIDAR_TASK_STACK, nullptr, LIDAR_TASK_PRIO, nullptr);

    // Wi-Fi 연결 후 micro-ROS
    ESP_ERROR_CHECK(uros_network_interface_initialize());
    xTaskCreate(micro_ros_task, "micro_ros_task",
                CONFIG_MICRO_ROS_APP_STACK, nullptr,
                CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr);
}
