/**
 * @file       pwm_servo.h
 * @brief      PWM 舵机控制模块 — 面向对象封装
 * @details    单舵机对象，绑定一个 TIM 定时器 + 一个通道
 *             角度范围 0.0 ~ 180.0 度，映射到 PWM 脉宽
 */
#ifndef PWM_SERVO_H
#define PWM_SERVO_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/**
 * @brief 单舵机对象结构体
 */
typedef struct Servo_t {
    /* ===== 绑定硬件 ===== */
    TIM_HandleTypeDef *htim;   /* 绑定的定时器句柄 (TIM4 等) */
    uint32_t           channel; /* 绑定的通道 (TIM_CHANNEL_1~4) */

    /* ===== 脉宽参数 ===== */
    uint16_t           min_pulse; /* 0° 对应脉宽 (默认 500us) */
    uint16_t           max_pulse; /* 180° 对应脉宽 (默认 2500us) */

    /* ===== 状态 ===== */
    float              current_angle; /* 当前角度 */

    /* ===== 方法指针 ===== */
    void (*Init)(struct Servo_t *self, TIM_HandleTypeDef *htim, uint32_t channel);
    void (*SetAngle)(struct Servo_t *self, float angle);
    void (*PushBall)(struct Servo_t *self);
} Servo_t;

/* ===== 全局单例声明 ===== */
extern Servo_t g_ServoPush;

#endif /* PWM_SERVO_H */
