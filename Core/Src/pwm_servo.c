/**
 * @file       pwm_servo.c
 * @brief      PWM 舵机控制模块 — 实现
 * @details    每个 Servo_t 实例绑定一个 TIM + 通道
 *             脉宽计算: pulse = min_pulse + (angle / 180.0f) * (max_pulse - min_pulse)
 *             CCR 设置:  __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)pulse)
 *             注意: 定时器已在 CubeMX 配置为 PSC=83, ARR=19999, 1 Tick = 1us
 */
#include "pwm_servo.h"
#include "cmsis_os.h"

/* ================================================================ */
/* ===== 内部函数 ===== */
/* ================================================================ */

/**
 * @brief  计算给定角度对应的 PWM 脉宽 (单位: us)
 */
static uint32_t angle_to_pulse(const Servo_t *self, float angle)
{
    float pulse = (float)self->min_pulse
                + (angle / 180.0f) * (float)(self->max_pulse - self->min_pulse);
    return (uint32_t)pulse;
}

/* ================================================================ */
/* ===== 方法实现 ===== */
/* ================================================================ */

/**
 * @brief  初始化 — 绑定定时器和通道，启动 PWM 输出
 */
static void Servo_Init(Servo_t *self, TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (self == NULL || htim == NULL) return;

    self->htim    = htim;
    self->channel = channel;
    self->current_angle = 0.0f;

    /* 启动 PWM 输出 */
    HAL_TIM_PWM_Start(htim, channel);
}

/**
 * @brief  设置绝对角度
 * @param angle  目标角度，范围 0.0 ~ 180.0
 */
static void Servo_SetAngle(Servo_t *self, float angle)
{
    if (self == NULL || self->htim == NULL) return;

    /* 输入限幅 */
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;

    /* 计算脉宽并设置 CCR */
    uint32_t pulse = angle_to_pulse(self, angle);
    __HAL_TIM_SET_COMPARE(self->htim, self->channel, pulse);

    self->current_angle = angle;
}

/**
 * @brief  执行拨弹动作
 *         转到 120° → 等待 200ms → 转回 90°
 */
static void Servo_PushBall(Servo_t *self)
{
    if (self == NULL) return;

    Servo_SetAngle(self, 120.0f);   /* 推球角度 */
    osDelay(200);                   /* 等待机械动作完成 */
    Servo_SetAngle(self, 90.0f);    /* 退回角度 */
}

/* ================================================================ */
/* ===== 全局实例化 ===== */
/* ================================================================ */

/**
 * @brief  推球舵机全局实例
 *         初始化代码: g_ServoPush.Init(&g_ServoPush, &htim4, TIM_CHANNEL_1);
 */
Servo_t g_ServoPush = {
    .htim           = NULL,
    .channel        = 0,
    .min_pulse     = 500,    /* 0°  对应 0.5ms */
    .max_pulse     = 2500,   /* 180° 对应 2.5ms */
    .current_angle  = 0.0f,
    .Init          = Servo_Init,
    .SetAngle      = Servo_SetAngle,
    .PushBall      = Servo_PushBall,
};
