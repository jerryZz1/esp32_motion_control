// ==================== ESP32-S3 + micro-ROS 串口控制主程序 ====================
// - 通信方式：serial，通过 USB 串口连接 micro_ros_agent
// - 功能：
//    * 差速底盘：订阅 /cmd_vel，控制左右轮步进电机
//    * 导轨轴：订阅 /cmd_vel_axis，控制 Y / Z 步进电机
//    * DC 电机：订阅 /dc_motor_cmd，控制直流电机
//    * 发布编码器计数 + DC 电机当前输出
// - 特点：
//    * 上电后会等待 Agent 可用（rmw_uros_ping_agent）再初始化
//    * 删除了「循环中频繁 esp_restart 重启」的逻辑，避免无限重启
// ============================================================================

#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int64.h>
#include <std_msgs/msg/float32.h>

#include <rmw_microros/rmw_microros.h>   // rmw_uros_ping_agent()
#include "esp_system.h"                  // 如需 esp_restart()

// ==================== 硬件引脚定义 ====================
// 步进电机：Y / Z 轴导轨、左右轮
#define STEP_Y  1
#define DIR_Y   2
#define STEP_Z  16
#define DIR_Z   15
#define STEP_R  6   // 右轮步进脉冲
#define DIR_R   5   // 右轮方向
#define STEP_L  37
#define DIR_L   36

// 编码器
#define ENC_L_A 42
#define ENC_L_B 41
#define ENC_R_A 39
#define ENC_R_B 38

// DC 电机
#define DC_PWM      17
#define DC_DI1      18
#define DC_DI2      8
#define DC_PWM_CH   5
#define DC_PWM_FREQ 20000
#define DC_PWM_RES  10

// ==================== 控制参数 ====================
constexpr int   PPR_WHEEL   = 16000;   // 左右轮每转脉冲数
constexpr int   PPR_YZ      = 32000;   // Y/Z 轴每转脉冲数
constexpr int   MAX_FREQ    = 200000;  // 步进最大频率 Hz
constexpr float MAX_ACC     = 5.0f;    // 步进轴加速度 (rps/s)
constexpr float WHEEL_BASE  = 0.5f;    // 轮距 m
constexpr float WHEEL_RADIUS= 0.1f;    // 轮半径 m

// 死区和启动补偿
constexpr float MIN_EFFECTIVE_RPS  = 0.1f;   // 低速补偿阈值
constexpr float START_BOOST_FACTOR = 1.5f;   // 起步放大系数

// 步进 PWM 通道（仅用于步进轴）
enum StepperPwmChannel : uint8_t {
    PWM_CH_Y = 0,
    PWM_CH_Z = 1,
    PWM_CH_L = 2,
    PWM_CH_R = 3,
    PWM_CH_COUNT
};

// ==================== 全局状态 ====================
// 编码器
volatile long enc_l = 0;
volatile long enc_r = 0;

// 目标 / 当前 速度（单位：轮子为 rps，导轨为 rps 或等效）
float tgt_y = 0, tgt_z = 0, tgt_l = 0, tgt_r = 0;
float cur_y = 0, cur_z = 0, cur_l = 0, cur_r = 0;

// DC 电机 [-1,1]：目标 / 当前
float tgt_dc = 0.0f;
float cur_dc = 0.0f;

// 时间戳
unsigned long last_us = 0;

// 左轮方向是否反转
bool invert_left_direction = true;

// ==================== micro-ROS 全局句柄 ====================
rcl_allocator_t   allocator;
rclc_support_t    support;
rcl_node_t        node;
rcl_subscription_t sub_cmdvel;
rcl_subscription_t sub_axis;
rcl_subscription_t sub_dc_motor;
rcl_publisher_t    pub_enc_l;
rcl_publisher_t    pub_enc_r;
rcl_publisher_t    pub_dc;
rclc_executor_t    executor;

// 消息缓存
geometry_msgs__msg__Twist  msg_cmdvel;
geometry_msgs__msg__Twist  msg_axis;
std_msgs__msg__Int64       msg_l;
std_msgs__msg__Int64       msg_r;
std_msgs__msg__Float32     msg_dc_status;

// ==================== FAST GPIO READ ====================
inline bool fastRead(uint8_t pin) {
    return (GPIO.in >> pin) & 0x1;
}

// ==================== 编码器中断 ====================
void IRAM_ATTR enc_l_a() {
    bool a = fastRead(ENC_L_A);
    bool b = fastRead(ENC_L_B);
    enc_l += (a == b) ? 1 : -1;
}
void IRAM_ATTR enc_l_b() {
    bool a = fastRead(ENC_L_A);
    bool b = fastRead(ENC_L_B);
    enc_l += (a != b) ? 1 : -1;
}
void IRAM_ATTR enc_r_a() {
    bool a = fastRead(ENC_R_A);
    bool b = fastRead(ENC_R_B);
    enc_r += (a == b) ? 1 : -1;
}
void IRAM_ATTR enc_r_b() {
    bool a = fastRead(ENC_R_A);
    bool b = fastRead(ENC_R_B);
    enc_r += (a != b) ? 1 : -1;
}

// ==================== 步进 PWM 输出（带起步和死区补偿） ====================
void apply_pwm(uint8_t ch, int step_pin, int dir_pin, float rps, int ppr) {
    // 为每个步进通道记录上一周期的转速
    static float last_rps[PWM_CH_COUNT] = {0};

    if (ch >= PWM_CH_COUNT) {
        return; // 防御式检查
    }

    float effective_rps = rps;

    // 小速度自动抬起来一点，避免卡在死区不动
    if (fabs(rps) > 0 && fabs(rps) < MIN_EFFECTIVE_RPS) {
        effective_rps = (rps > 0 ? MIN_EFFECTIVE_RPS : -MIN_EFFECTIVE_RPS);
    }

    // 从静止突然有较大目标速度时，给一点启动 boost
    if (fabs(last_rps[ch]) < 0.01f && fabs(rps) > 0.05f) {
        effective_rps *= START_BOOST_FACTOR;
    }
    last_rps[ch] = rps;

    // 由 rps → 脉冲频率
    float freq = fabs(effective_rps) * ppr;
    freq = constrain(freq, 0.0f, (float)MAX_FREQ);

    // 方向输出
    bool dir_state = (effective_rps >= 0.0f) ? HIGH : LOW;
    if (ch == PWM_CH_L && invert_left_direction) {
        dir_state = !dir_state;
    }
    digitalWrite(dir_pin, dir_state);

    // 设置 PWM
    if (freq > 1.0f) {
        ledcSetup(ch, freq, 8);
        ledcWrite(ch, 128);   // 50% 占空比方波
    } else {
        ledcWrite(ch, 0);
    }
}

// ==================== 速度平滑（简单梯形加减速） ====================
void update_speed(float &cur, float tgt, float dt) {
    float acc = MAX_ACC;

    // 从静止起步时稍微给大一点加速度
    if (fabs(cur) < 0.01f && fabs(tgt) > 0.05f) {
        acc = MAX_ACC * 2.0f;
    }

    if (cur < tgt) {
        cur = min(cur + acc * dt, tgt);
    } else if (cur > tgt) {
        cur = max(cur - acc * dt, tgt);
    }

    // 非常小的值视为 0，避免抖动
    if (fabs(cur) < 0.001f) {
        cur = 0.0f;
    }
}

// ==================== ROS 回调：差速底盘 /cmd_vel ====================
void cb_diff(const void *msgin) {
    const auto *msg = (const geometry_msgs__msg__Twist *)msgin;

    const float v = msg->linear.x;      // 线速度 m/s
    const float w = msg->angular.z;     // 角速度 rad/s

    const float vL = v - w * WHEEL_BASE / 2.0f;
    const float vR = v + w * WHEEL_BASE / 2.0f;

    // 线速度 → 轮速 rps
    tgt_l = vL / (2.0f * PI * WHEEL_RADIUS);
    tgt_r = vR / (2.0f * PI * WHEEL_RADIUS);
}

// ==================== ROS 回调：导轨轴 /cmd_vel_axis ====================
void cb_axis(const void *msgin) {
    const auto *msg = (const geometry_msgs__msg__Twist *)msgin;

    // 这里约定：
    // linear.x → Y 轴目标速度（rps 或等效）
    // linear.y → Z 轴目标速度
    tgt_y = msg->linear.x;
    tgt_z = msg->linear.y;
}

// ==================== ROS 回调：DC 电机 /dc_motor_cmd ====================
void cb_dc(const void *msgin) {
    const auto *msg = (const std_msgs__msg__Float32 *)msgin;
    // 限幅到 [-1, 1]
    tgt_dc = constrain(msg->data, -1.0f, 1.0f);
}

// ==================== ROS 实体初始化 ====================
bool create_ros() {
    allocator = rcl_get_default_allocator();

    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) {
        return false;
    }

    if (rclc_node_init_default(&node, "esp32s3", "", &support) != RCL_RET_OK) {
        return false;
    }

    // 订阅 /cmd_vel
    if (rclc_subscription_init_default(
            &sub_cmdvel,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "cmd_vel") != RCL_RET_OK) {
        return false;
    }

    // 订阅 /cmd_vel_axis
    if (rclc_subscription_init_default(
            &sub_axis,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "cmd_vel_axis") != RCL_RET_OK) {
        return false;
    }

    // 订阅 /dc_motor_cmd
    if (rclc_subscription_init_default(
            &sub_dc_motor,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            "dc_motor_cmd") != RCL_RET_OK) {
        return false;
    }

    // 发布编码器
    if (rclc_publisher_init_default(
            &pub_enc_l,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int64),
            "encoder_left") != RCL_RET_OK) {
        return false;
    }

    if (rclc_publisher_init_default(
            &pub_enc_r,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int64),
            "encoder_right") != RCL_RET_OK) {
        return false;
    }

    // 发布 DC 电机状态
    if (rclc_publisher_init_default(
            &pub_dc,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
            "dc_motor_status") != RCL_RET_OK) {
        return false;
    }

    // executor：处理三个订阅
    if (rclc_executor_init(&executor, &support.context, 3, &allocator) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_subscription(
            &executor, &sub_cmdvel, &msg_cmdvel, cb_diff,
            ON_NEW_DATA) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_subscription(
            &executor, &sub_axis, &msg_axis, cb_axis,
            ON_NEW_DATA) != RCL_RET_OK) {
        return false;
    }

    if (rclc_executor_add_subscription(
            &executor, &sub_dc_motor, &msg_dc_status, cb_dc,
            ON_NEW_DATA) != RCL_RET_OK) {
        return false;
    }

    return true;
}

// ==================== DC 电机输出 ====================
void update_dc_motor(float /*dt*/) {
    // 一阶低通滤波，平滑 DC 输出
    constexpr float alpha = 0.05f;
    cur_dc = (1.0f - alpha) * cur_dc + alpha * tgt_dc;

    if (cur_dc > 0.001f) {
        digitalWrite(DC_DI1, HIGH);
        digitalWrite(DC_DI2, LOW);
    } else if (cur_dc < -0.001f) {
        digitalWrite(DC_DI1, LOW);
        digitalWrite(DC_DI2, HIGH);
    } else {
        digitalWrite(DC_DI1, LOW);
        digitalWrite(DC_DI2, LOW);
    }

    const int pwm_val = (int)(fabs(cur_dc) * ((1 << DC_PWM_RES) - 1));
    ledcWrite(DC_PWM_CH, pwm_val);
}

// ==================== 启动方向测试 ====================
void test_directions() {
    Serial.println("Testing motor directions...");

    // 左轮
    digitalWrite(DIR_L, HIGH);
    ledcWrite(PWM_CH_L, 128);
    delay(1000);
    ledcWrite(PWM_CH_L, 0);
    delay(500);

    // 右轮
    digitalWrite(DIR_R, HIGH);
    ledcWrite(PWM_CH_R, 128);
    delay(1000);
    ledcWrite(PWM_CH_R, 0);
    delay(500);

    Serial.println("Direction test complete");
}

// ==================== micro-ROS 任务（串口 + 等待 Agent + 自动重连） ====================
void microros_task(void * /*p*/) {
    while (true) {

        // ---------- 1. 等待 Agent 可用 ----------
        Serial.println("[micro-ROS] Waiting for agent over serial...");
        while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
            Serial.println("[micro-ROS] Agent not available, retrying...");
            vTaskDelay(1000 / portTICK_PERIOD_MS);
        }

        Serial.println("[micro-ROS] Agent available, creating ROS entities...");
        if (!create_ros()) {
            Serial.println("[micro-ROS] create_ros() failed, will retry...");
            // 简单等一秒再回到 while(true) 顶部重新等 agent
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }
        Serial.println("[micro-ROS] micro-ROS initialized!");

        // ---------- 2. 正常运行阶段 ----------
        unsigned long last_pub  = 0;
        unsigned long last_ping = 0;
        int           ping_fail_count = 0;

        while (true) {
            // 处理订阅回调
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

            unsigned long now = millis();

            // 2.1 周期发布编码器 & DC 状态
            if (now - last_pub > 200) {
                noInterrupts();
                msg_l.data = enc_l;
                msg_r.data = enc_r;
                interrupts();

                msg_dc_status.data = cur_dc;

                (void)rcl_publish(&pub_enc_l, &msg_l, NULL);
                (void)rcl_publish(&pub_enc_r, &msg_r, NULL);
                (void)rcl_publish(&pub_dc, &msg_dc_status, NULL);

                last_pub = now;
            }

            // 2.2 周期检测 Agent 是否还在线（比如 1s 一次）
            if (now - last_ping > 1000) {
                rmw_ret_t ret = rmw_uros_ping_agent(100, 1);  // 100ms 超时
                if (ret != RMW_RET_OK) {
                    ping_fail_count++;
                    Serial.printf("[micro-ROS] ping agent failed (%d)\n", ping_fail_count);
                } else {
                    ping_fail_count = 0;   // 连通一次就清零
                }

                // 连续 N 次失败再认为掉线，避免抖动
                if (ping_fail_count >= 3) {
                    Serial.println("[micro-ROS] Agent lost, cleaning up and reconnecting...");

                    // ---------- 3. 清理所有 ROS 实体 ----------
                    rclc_executor_fini(&executor);

                    rcl_publisher_fini(&pub_enc_l, &node);
                    rcl_publisher_fini(&pub_enc_r, &node);
                    rcl_publisher_fini(&pub_dc,    &node);

                    rcl_subscription_fini(&sub_cmdvel,   &node);
                    rcl_subscription_fini(&sub_axis,     &node);
                    rcl_subscription_fini(&sub_dc_motor, &node);

                    rcl_node_fini(&node);
                    rclc_support_fini(&support);
                    rcl_reset_error();

                    // 跳出内层 while，回到最外层 while(true)，重新等 Agent
                    break;
                }

                last_ping = now;
            }

            vTaskDelay(5 / portTICK_PERIOD_MS);
        }

        // 回到外层 while(true)，再次等待 Agent
    }
}


// ==================== setup：硬件 + micro-ROS 初始化 ====================
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Starting ESP32-S3 Motor Controller (serial micro-ROS)...");

    // ⭐ 使用串口作为 micro-ROS 传输
    set_microros_serial_transports(Serial);

    // 步进方向引脚
    pinMode(DIR_Y, OUTPUT);
    pinMode(DIR_Z, OUTPUT);
    pinMode(DIR_L, OUTPUT);
    pinMode(DIR_R, OUTPUT);
    digitalWrite(DIR_Y, HIGH);
    digitalWrite(DIR_Z, HIGH);
    digitalWrite(DIR_L, HIGH);
    digitalWrite(DIR_R, HIGH);

    // 步进脉冲 PWM
    ledcAttachPin(STEP_Y, PWM_CH_Y);
    ledcAttachPin(STEP_Z, PWM_CH_Z);
    ledcAttachPin(STEP_L, PWM_CH_L);
    ledcAttachPin(STEP_R, PWM_CH_R);
    ledcSetup(PWM_CH_Y, 1000, 8);
    ledcSetup(PWM_CH_Z, 1000, 8);
    ledcSetup(PWM_CH_L, 1000, 8);
    ledcSetup(PWM_CH_R, 1000, 8);

    // DC 电机
    pinMode(DC_DI1, OUTPUT);
    pinMode(DC_DI2, OUTPUT);
    digitalWrite(DC_DI1, LOW);
    digitalWrite(DC_DI2, LOW);
    ledcAttachPin(DC_PWM, DC_PWM_CH);
    ledcSetup(DC_PWM_CH, DC_PWM_FREQ, DC_PWM_RES);
    ledcWrite(DC_PWM_CH, 0);

    // 编码器
    pinMode(ENC_L_A, INPUT_PULLUP);
    pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_A, INPUT_PULLUP);
    pinMode(ENC_R_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_L_A), enc_l_a, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_L_B), enc_l_b, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_R_A), enc_r_a, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENC_R_B), enc_r_b, CHANGE);

    // 上电方向测试（只执行一次）
    test_directions();

    last_us = micros();

    // micro-ROS 放到另一个核心运行
    xTaskCreatePinnedToCore(microros_task, "uros", 8192, NULL, 1, NULL, 1);

    Serial.println("Setup complete!");
}

// ==================== loop：实时控制主循环 ====================
void loop() {
    const unsigned long now = micros();
    const float dt = (now - last_us) / 1e6f;
    last_us = now;

    // 更新目标 → 当前速度（平滑）
    update_speed(cur_y,  tgt_y,  dt);
    update_speed(cur_z,  tgt_z,  dt);
    update_speed(cur_l,  tgt_l,  dt);
    update_speed(cur_r,  tgt_r,  dt);
    update_speed(cur_dc, tgt_dc, dt);   // DC 平滑速度

    // 步进输出
    apply_pwm(PWM_CH_Y, STEP_Y, DIR_Y, cur_y, PPR_YZ);
    apply_pwm(PWM_CH_Z, STEP_Z, DIR_Z, cur_z, PPR_YZ);
    apply_pwm(PWM_CH_L, STEP_L, DIR_L, cur_l, PPR_WHEEL);
    apply_pwm(PWM_CH_R, STEP_R, DIR_R, cur_r, PPR_WHEEL);

    // DC 输出
    update_dc_motor(dt);

    delay(5);
}
