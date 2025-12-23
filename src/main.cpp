#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <rmw_microros/rmw_microros.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ===== pins =====
#define STEP_R  6
#define DIR_R   5
#define STEP_L  37
#define DIR_L   36

// ===== params =====
constexpr int   PPR_WHEEL     = 16000;
constexpr int   MAXI0          = 0;            // left pwm channel
constexpr int   RI0          = 1;            // right pwm channel
constexpr int   MAX_FREQ_HZ   = 200000;
constexpr float MAX_ACC_RPS2  = 5.0f;         // rps/s
constexpr float WHEEL_BASE_M  = 0.5f;
constexpr float WHEEL_R_M     = 0.1f;

constexpr uint32_t CMD_TIMEOUT_MS = 250;      // 超时置零：按你工控机频率调整

// ===== target/current =====
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
float tgt_l = 0.0f, tgt_r = 0.0f;
float cur_l = 0.0f, cur_r = 0.0f;
volatile uint32_t last_cmd_ms = 0;

bool invert_left_direction = true;

// ===== micro-ROS handles =====
rcl_allocator_t   allocator;
rclc_support_t    support;
rcl_node_t        node;
rcl_subscription_t sub_cmdvel;
rclc_executor_t   executor;
geometry_msgs__msg__Twist msg_cmdvel;

static inline float clampf(float x, float lo, float hi) {
  return (x < lo) ? lo : (x > hi) ? hi : x;
}

static void update_speed(float &cur, float tgt, float dt) {
  float step = MAX_ACC_RPS2 * dt;
  if (cur < tgt) cur = min(cur + step, tgt);
  else if (cur > tgt) cur = max(cur - step, tgt);
  if (fabs(cur) < 1e-4f) cur = 0.0f;
}

// 只负责：根据 rps 输出方向 + PWM 频率
static void stepper_out(int pwm_ch, int step_pin, int dir_pin, float rps, bool invert_dir=false) {
  bool dir = (rps >= 0.0f);
  if (invert_dir) dir = !dir;
  digitalWrite(dir_pin, dir ? HIGH : LOW);

  float freq = fabs(rps) * PPR_WHEEL;
  freq = clampf(freq, 0.0f, (float)MAX_FREQ_HZ);

  if (freq < 1.0f) {
    ledcWrite(pwm_ch, 0);
    return;
  }

  // 运行中只更新频率：推荐 ledcWriteTone（Arduino-ESP32 支持）
  ledcWriteTone(pwm_ch, freq);
  ledcWrite(pwm_ch, 128); // 50% duty
}

// /cmd_vel 回调：只写目标 + 更新时间戳（临界区保护）
void cb_cmdvel(const void *msgin) {
  const auto *msg = (const geometry_msgs__msg__Twist *)msgin;
  const float v = msg->linear.x;
  const float w = msg->angular.z;

  const float vL = v - w * WHEEL_BASE_M * 0.5f;
  const float vR = v + w * WHEEL_BASE_M * 0.5f;

  const float new_tgt_l = vL / (2.0f * PI * WHEEL_R_M);
  const float new_tgt_r = vR / (2.0f * PI * WHEEL_R_M);

  portENTER_CRITICAL(&mux);
  tgt_l = new_tgt_l;
  tgt_r = new_tgt_r;
  last_cmd_ms = millis();
  portEXIT_CRITICAL(&mux);
}

bool create_ros() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "esp32_slim", "", &support) != RCL_RET_OK) return false;

  if (rclc_subscription_init_default(
        &sub_cmdvel,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel") != RCL_RET_OK) return false;

  if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub_cmdvel, &msg_cmdvel, cb_cmdvel, ON_NEW_DATA) != RCL_RET_OK) return false;

  return true;
}

void microros_task(void *p) {
  (void)p;

  while (true) {
    // 1) 等 agent
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    if (!create_ros()) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      continue;
    }

    // 2) 正常 spin + 掉线检测
    int fail = 0;
    uint32_t last_ping = millis();

    while (true) {
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

      uint32_t now = millis();
      if (now - last_ping > 1000) {
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) fail++;
        else fail = 0;

        if (fail >= 3) {
          // 清理
          rclc_executor_fini(&executor);
          rcl_subscription_fini(&sub_cmdvel, &node);
          rcl_node_fini(&node);
          rclc_support_fini(&support);
          rcl_reset_error();
          break;
        }
        last_ping = now;
      }
      vTaskDelay(5 / portTICK_PERIOD_MS);
    }
  }
}

void setup() {
  // 尽量少打印，避免干扰 transport
  Serial.begin(115200);
  delay(300);

  set_microros_serial_transports(Serial);

  pinMode(DIR_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  digitalWrite(DIR_L, HIGH);
  digitalWrite(DIR_R, HIGH);

  ledcAttachPin(STEP_L, RI0);
  ledcAttachPin(STEP_R, RI0 + 1);

  // 固定分辨率一次性配置
  ledcSetup(RI0,     1000, 8);
  ledcSetup(RI0 + 1, 1000, 8);

  ledcWrite(RI0, 0);
  ledcWrite(RI0 + 1, 0);

  last_cmd_ms = millis();

  xTaskCreatePinnedToCore(microros_task, "uros", 8192, NULL, 1, NULL, 1);
}

void loop() {
  static uint32_t last_us = micros();
  uint32_t now_us = micros();
  float dt = (now_us - last_us) / 1e6f;
  last_us = now_us;

  float local_tgt_l, local_tgt_r;
  uint32_t last_ms;
  portENTER_CRITICAL(&mux);
  local_tgt_l = tgt_l;
  local_tgt_r = tgt_r;
  last_ms = last_cmd_ms;
  portEXIT_CRITICAL(&mux);

  // 超时置零（安全兜底）
  if (millis() - last_ms > CMD_TIMEOUT_MS) {
    local_tgt_l = 0.0f;
    local_tgt_r = 0.0f;
  }

  update_speed(cur_l, local_tgt_l, dt);
  update_speed(cur_r, local_tgt_r, dt);

  stepper_out(RI0,     STEP_L, DIR_L, cur_l, invert_left_direction);
  stepper_out(RI0 + 1, STEP_R, DIR_R, cur_r, false);

  delay(5);
}
