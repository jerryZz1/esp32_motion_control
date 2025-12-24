#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>
#include <rmw_microros/rmw_microros.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ===================== PINS =====================
// --- chassis stepper ---
#define STEP_R  6
#define DIR_R   5
#define STEP_L  37
#define DIR_L   36

// --- axis stepper (confirmed) ---
#define STEP_Y  1
#define DIR_Y   2
#define STEP_Z  16
#define DIR_Z   15

// --- DC motor (蛟龙螺旋推进) ---
#define DC_PWM   17
#define DC_DI1   18
#define DC_DI2   8

// ===================== PARAMS =====================
// pulses per revolution
constexpr int   PPR_WHEEL     = 16000;
constexpr int   PPR_AXIS      = 32000;

// LEDC channels (avoid collisions)
constexpr int   CH_L_PWM      = 1;
constexpr int   CH_R_PWM      = 2;
constexpr int   CH_Y_PWM      = 3;
constexpr int   CH_Z_PWM      = 4;

constexpr int   DC_PWM_CH     = 5;
constexpr int   DC_PWM_FREQ   = 20000;
constexpr int   DC_PWM_RES    = 10;     // 0..1023

constexpr int   MAX_FREQ_HZ   = 200000; // step pulse max
constexpr float MAX_ACC_RPS2  = 5.0f;   // rps/s (for wheels & axis)

constexpr float WHEEL_BASE_M  = 0.5f;
constexpr float WHEEL_R_M     = 0.1f;

// timeouts (ms)
constexpr uint32_t CMD_TIMEOUT_MS      = 250;  // /cmd_vel
constexpr uint32_t AXIS_TIMEOUT_MS     = 250;  // /cmd_vel_axis
constexpr uint32_t DC_CMD_TIMEOUT_MS   = 250;  // /dc_motor_cmd

// DC smoothing (lightweight)
constexpr float DC_ALPHA = 0.08f; // 0.05~0.15

// ===================== STATE =====================
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// chassis targets/currents (rps)
float tgt_l = 0.0f, tgt_r = 0.0f;
float cur_l = 0.0f, cur_r = 0.0f;
volatile uint32_t last_cmd_ms = 0;

// axis targets/currents (rps or your agreed unit)
float tgt_y = 0.0f, tgt_z = 0.0f;
float cur_y = 0.0f, cur_z = 0.0f;
volatile uint32_t last_axis_ms = 0;

// DC target/current [-1,1]
float tgt_dc = 0.0f;
float cur_dc = 0.0f;
volatile uint32_t last_dc_cmd_ms = 0;

bool invert_left_direction = true;

// ===================== micro-ROS HANDLES =====================
rcl_allocator_t    allocator;
rclc_support_t     support;
rcl_node_t         node;

rcl_subscription_t sub_cmdvel;
rcl_subscription_t sub_axis;
rcl_subscription_t sub_dc;

rclc_executor_t    executor;

// message buffers
geometry_msgs__msg__Twist  msg_cmdvel;
geometry_msgs__msg__Twist  msg_axis;
std_msgs__msg__Float32     msg_dc;

// ===================== HELPERS =====================
static inline float clampf(float x, float lo, float hi) {
  return (x < lo) ? lo : (x > hi) ? hi : x;
}

static void update_speed(float &cur, float tgt, float dt) {
  float step = MAX_ACC_RPS2 * dt;
  if (cur < tgt) cur = min(cur + step, tgt);
  else if (cur > tgt) cur = max(cur - step, tgt);
  if (fabs(cur) < 1e-4f) cur = 0.0f;
}

// rps -> pulse freq and output using LEDC
static void stepper_out(int pwm_ch, int dir_pin, float rps, int ppr, bool invert_dir=false) {
  bool dir = (rps >= 0.0f);
  if (invert_dir) dir = !dir;
  digitalWrite(dir_pin, dir ? HIGH : LOW);

  float freq = fabs(rps) * (float)ppr;
  freq = clampf(freq, 0.0f, (float)MAX_FREQ_HZ);

  if (freq < 1.0f) {
    ledcWrite(pwm_ch, 0);
    return;
  }

  ledcWriteTone(pwm_ch, freq);
  ledcWrite(pwm_ch, 128); // 50% duty
}

static void dc_out(float x_norm) {
  x_norm = clampf(x_norm, -1.0f, 1.0f);

  if (fabs(x_norm) < 0.02f) {
    digitalWrite(DC_DI1, LOW);
    digitalWrite(DC_DI2, LOW);
    ledcWrite(DC_PWM_CH, 0);
    return;
  }

  if (x_norm > 0.0f) {
    digitalWrite(DC_DI1, HIGH);
    digitalWrite(DC_DI2, LOW);
  } else {
    digitalWrite(DC_DI1, LOW);
    digitalWrite(DC_DI2, HIGH);
  }

  int pwm = (int)(fabs(x_norm) * ((1 << DC_PWM_RES) - 1));
  pwm = constrain(pwm, 0, (1 << DC_PWM_RES) - 1);
  ledcWrite(DC_PWM_CH, pwm);
}

// ===================== CALLBACKS =====================
// /cmd_vel -> chassis target rps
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

// /cmd_vel_axis -> axis target (Y = linear.x, Z = linear.y)
void cb_axis(const void *msgin) {
  const auto *msg = (const geometry_msgs__msg__Twist *)msgin;

  portENTER_CRITICAL(&mux);
  tgt_y = msg->linear.x;
  tgt_z = msg->linear.y;
  last_axis_ms = millis();
  portEXIT_CRITICAL(&mux);
}

// /dc_motor_cmd -> DC target [-1,1]
void cb_dc(const void *msgin) {
  const auto *msg = (const std_msgs__msg__Float32 *)msgin;

  float x = clampf(msg->data, -1.0f, 1.0f);

  portENTER_CRITICAL(&mux);
  tgt_dc = x;
  last_dc_cmd_ms = millis();
  portEXIT_CRITICAL(&mux);
}

// ===================== ROS ENTITY CREATE =====================
bool create_ros() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "esp32_slim", "", &support) != RCL_RET_OK) return false;

  // /cmd_vel
  if (rclc_subscription_init_default(
        &sub_cmdvel,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel") != RCL_RET_OK) return false;

  // /cmd_vel_axis
  if (rclc_subscription_init_default(
        &sub_axis,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel_axis") != RCL_RET_OK) return false;

  // /dc_motor_cmd
  if (rclc_subscription_init_default(
        &sub_dc,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "dc_motor_cmd") != RCL_RET_OK) return false;

  // executor: 3 subs
  if (rclc_executor_init(&executor, &support.context, 3, &allocator) != RCL_RET_OK) return false;

  if (rclc_executor_add_subscription(&executor, &sub_cmdvel, &msg_cmdvel, cb_cmdvel, ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub_axis,   &msg_axis,   cb_axis,   ON_NEW_DATA) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &sub_dc,     &msg_dc,     cb_dc,     ON_NEW_DATA) != RCL_RET_OK) return false;

  return true;
}

static void fini_ros_entities() {
  rclc_executor_fini(&executor);

  rcl_subscription_fini(&sub_cmdvel, &node);
  rcl_subscription_fini(&sub_axis,   &node);
  rcl_subscription_fini(&sub_dc,     &node);

  rcl_node_fini(&node);
  rclc_support_fini(&support);
  rcl_reset_error();
}

// ===================== micro-ROS TASK =====================
void microros_task(void *p) {
  (void)p;

  while (true) {
    // 1) wait agent
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
    }

    if (!create_ros()) {
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      continue;
    }

    // 2) run + reconnect
    int fail = 0;
    uint32_t last_ping = millis();

    while (true) {
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

      uint32_t now = millis();
      if (now - last_ping > 1000) {
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) fail++;
        else fail = 0;

        if (fail >= 3) {
          fini_ros_entities();
          break;
        }
        last_ping = now;
      }

      vTaskDelay(5 / portTICK_PERIOD_MS);
    }
  }
}

// ===================== SETUP/LOOP =====================
void setup() {
  Serial.begin(115200);
  delay(300);

  set_microros_serial_transports(Serial);

  // --- DIR pins ---
  pinMode(DIR_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  pinMode(DIR_Y, OUTPUT);
  pinMode(DIR_Z, OUTPUT);

  digitalWrite(DIR_L, HIGH);
  digitalWrite(DIR_R, HIGH);
  digitalWrite(DIR_Y, HIGH);
  digitalWrite(DIR_Z, HIGH);

  // --- Stepper PWM pins ---
  ledcAttachPin(STEP_L, CH_L_PWM);
  ledcAttachPin(STEP_R, CH_R_PWM);
  ledcAttachPin(STEP_Y, CH_Y_PWM);
  ledcAttachPin(STEP_Z, CH_Z_PWM);

  ledcSetup(CH_L_PWM, 1000, 8);
  ledcSetup(CH_R_PWM, 1000, 8);
  ledcSetup(CH_Y_PWM, 1000, 8);
  ledcSetup(CH_Z_PWM, 1000, 8);

  ledcWrite(CH_L_PWM, 0);
  ledcWrite(CH_R_PWM, 0);
  ledcWrite(CH_Y_PWM, 0);
  ledcWrite(CH_Z_PWM, 0);

  // --- DC motor IO ---
  pinMode(DC_DI1, OUTPUT);
  pinMode(DC_DI2, OUTPUT);
  digitalWrite(DC_DI1, LOW);
  digitalWrite(DC_DI2, LOW);

  ledcAttachPin(DC_PWM, DC_PWM_CH);
  ledcSetup(DC_PWM_CH, DC_PWM_FREQ, DC_PWM_RES);
  ledcWrite(DC_PWM_CH, 0);

  // init timestamps
  uint32_t now = millis();
  last_cmd_ms = now;
  last_axis_ms = now;
  last_dc_cmd_ms = now;

  xTaskCreatePinnedToCore(microros_task, "uros", 8192, NULL, 1, NULL, 1);
}

void loop() {
  static uint32_t last_us = micros();
  uint32_t now_us = micros();
  float dt = (now_us - last_us) / 1e6f;
  last_us = now_us;

  // read targets atomically
  float local_tgt_l, local_tgt_r;
  float local_tgt_y, local_tgt_z;
  float local_tgt_dc;
  uint32_t last_ms, last_axis, last_dc;

  portENTER_CRITICAL(&mux);
  local_tgt_l  = tgt_l;
  local_tgt_r  = tgt_r;
  local_tgt_y  = tgt_y;
  local_tgt_z  = tgt_z;
  local_tgt_dc = tgt_dc;

  last_ms   = last_cmd_ms;
  last_axis = last_axis_ms;
  last_dc   = last_dc_cmd_ms;
  portEXIT_CRITICAL(&mux);

  // timeouts (local override)
  if (millis() - last_ms > CMD_TIMEOUT_MS) {
    local_tgt_l = 0.0f;
    local_tgt_r = 0.0f;
  }
  if (millis() - last_axis > AXIS_TIMEOUT_MS) {
    local_tgt_y = 0.0f;
    local_tgt_z = 0.0f;
  }
  if (millis() - last_dc > DC_CMD_TIMEOUT_MS) {
    local_tgt_dc = 0.0f;
  }

  // ramp wheels & axis
  update_speed(cur_l, local_tgt_l, dt);
  update_speed(cur_r, local_tgt_r, dt);
  update_speed(cur_y, local_tgt_y, dt);
  update_speed(cur_z, local_tgt_z, dt);

  // outputs
  stepper_out(CH_L_PWM, DIR_L, cur_l, PPR_WHEEL, invert_left_direction);
  stepper_out(CH_R_PWM, DIR_R, cur_r, PPR_WHEEL, false);

  stepper_out(CH_Y_PWM, DIR_Y, cur_y, PPR_AXIS, false);
  stepper_out(CH_Z_PWM, DIR_Z, cur_z, PPR_AXIS, false);

  // DC smoothing + output
  cur_dc = (1.0f - DC_ALPHA) * cur_dc + DC_ALPHA * local_tgt_dc;
  if (fabs(cur_dc) < 1e-3f) cur_dc = 0.0f;
  dc_out(cur_dc);

  delay(5);
}
