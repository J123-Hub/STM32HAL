/**
 * @file       app_tasks.c
 * @brief      FreeRTOS 任务与 IPC 通信层 — 实现
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   任务架构:
 *     Task_ControlLogic — CAN 电机直接控制 (USART1 命令解析)
 *     Task_Servo        — PWM 舵机控制 (TIM4)
 *     Task_Motor        — CAN 电机命令分发 (g_cmd_queue)
 *     Task_Monitor      — 系统状态监控 (1Hz)
 * ═══════════════════════════════════════════════════════════════════════
 */
#include "app_tasks.h"
#include "can_stepper.h"
#include "gpio.h"
#include <string.h>
#include <stdio.h>

/* ===== 外部舵机单例 ===== */
extern Servo_t g_ServoPush;

/* ===== 任务句柄定义 ===== */
osThreadId_t g_task_vision_handle        = NULL;
osThreadId_t g_task_servo_handle        = NULL;
osThreadId_t g_task_motor_handle        = NULL;
osThreadId_t g_task_monitor_handle      = NULL;
osThreadId_t g_task_control_handle      = NULL;
/* g_task_screen_handle 在 screen_protocol.c 中定义 */

/* ===== IPC 队列定义 ===== */
osMessageQueueId_t g_cmd_queue = NULL;

/* ===== Debug 命令队列（USART1 ISR → Task_ControlLogic）===== */
osMessageQueueId_t g_debug_cmd_queue = NULL;

/* ===== 系统状态 ===== */
osMutexId_t g_system_state_mutex = NULL;
SystemStatus_t g_system_status;

static bool s_is_initialized = false;

/* ================================================================ */
/* ===== 任务 1: 舵机控制 (TIM4) ===== */
/* ================================================================ */
void Task_Servo(void *argument)
{
    (void)argument;

    while (osKernelGetState() != osKernelRunning) {
        osDelay(1);
    }
    s_is_initialized = true;

    Command_t cmd;

    for (;;) {
        if (App_RecvCommand(&cmd, pdMS_TO_TICKS(50)) == false) {
            continue;
        }

        switch (cmd.type) {
            case CMD_TYPE_SERVO_MOVE:
                if (cmd.params.servo.channel == SERVO_CHANNEL_PUSH) {
                    g_ServoPush.SetAngle(&g_ServoPush, (float)cmd.params.servo.angle);
                }
                g_system_status.servo_angle[cmd.params.servo.channel] =
                    cmd.params.servo.angle;
                break;

            case CMD_TYPE_SERVO_STOP:
                g_ServoPush.SetAngle(&g_ServoPush, 90.0f);
                break;

            case CMD_TYPE_EMERGENCY_STOP:
                g_ServoPush.SetAngle(&g_ServoPush, 90.0f);
                break;

            default:
                break;
        }
    }
}

/* ================================================================ */
/* ===== 任务 2: 电机命令分发 ===== */
/* ================================================================ */
void Task_Motor(void *argument)
{
    (void)argument;

    while (osKernelGetState() != osKernelRunning) {
        osDelay(1);
    }

    while (!s_is_initialized) {
        osDelay(1);
    }

    Command_t cmd;

    for (;;) {
        if (App_RecvCommand(&cmd, 0) == false) {
            osDelay(1);
            continue;
        }

        switch (cmd.type) {
            case CMD_TYPE_EMERGENCY_STOP:
                FricWheel_Stop();
                break;

            case CMD_TYPE_SYSTEM_INIT:
                break;

            default:
                break;
        }
    }
}

/* ================================================================ */
/* ===== 任务 3: 系统监控 ===== */
/* ================================================================ */
void Task_Monitor(void *argument)
{
    (void)argument;

    while (osKernelGetState() != osKernelRunning) {
        osDelay(1);
    }
    osDelay(2000);

    uint32_t tick = 0;

    for (;;) {
        osDelay(pdMS_TO_TICKS(1000));
        tick++;

        osMutexAcquire(g_system_state_mutex, osWaitForever);

        g_system_status.uptime_ms = tick * 1000;

        g_system_status.servo_angle[0] = (int)g_ServoPush.current_angle;

        g_system_status.gimbal_pos[0]     = Gimbal_Yaw.current_angle;
        g_system_status.gimbal_speed[0]  = Gimbal_Yaw.current_speed;
        g_system_status.gimbal_enabled[0] = Gimbal_Yaw.is_enabled;
        g_system_status.gimbal_moving[0]  = (Gimbal_Yaw.current_speed != 0);

        g_system_status.gimbal_pos[1]     = Gimbal_Pitch.current_angle;
        g_system_status.gimbal_speed[1]   = Gimbal_Pitch.current_speed;
        g_system_status.gimbal_enabled[1] = Gimbal_Pitch.is_enabled;
        g_system_status.gimbal_moving[1]  = (Gimbal_Pitch.current_speed != 0);

        g_system_status.fric_rpm[0]     = Fric_Left.current_speed;
        g_system_status.fric_rpm[1]     = Fric_Right.current_speed;
        g_system_status.fric_running[0] = (Fric_Left.current_speed != 0);
        g_system_status.fric_running[1] = (Fric_Right.current_speed != 0);

        osMutexRelease(g_system_state_mutex);

        App_PrintStatus();
    }
}

/* ================================================================ */
/* ===== IPC 辅助函数 ===== */
/* ================================================================ */

bool App_SendCommand(Command_t *cmd, uint32_t timeout_ms)
{
    if (g_cmd_queue == NULL || cmd == NULL) {
        return false;
    }
    osStatus_t ret = osMessageQueuePut(
        g_cmd_queue, cmd, 0,
        (timeout_ms == 0) ? osWaitForever : pdMS_TO_TICKS(timeout_ms));
    return (ret == osOK);
}

bool App_RecvCommand(Command_t *cmd, uint32_t timeout_ms)
{
    if (g_cmd_queue == NULL || cmd == NULL) {
        return false;
    }
    osStatus_t ret = osMessageQueueGet(
        g_cmd_queue, cmd, NULL,
        (timeout_ms == 0) ? osWaitForever : pdMS_TO_TICKS(timeout_ms));
    return (ret == osOK);
}

void App_EmergencyStop(void)
{
    g_ServoPush.SetAngle(&g_ServoPush, 90.0f);
    FricWheel_Stop();

    if (g_cmd_queue != NULL) {
        osMessageQueueReset(g_cmd_queue);
    }
}

void App_PrintStatus(void)
{
    osMutexAcquire(g_system_state_mutex, osWaitForever);

    printf(
        "\r\n[STATUS] t=%lu s | "
        "Servo: %.1f deg | balls=%u | "
        "ID1(Yaw): pos=%+ld spd=%d en=%d | "
        "ID2(Pitch): pos=%+ld spd=%d en=%d | "
        "ID3(FricL): rpm=%ld en=%d | "
        "ID4(FricR): rpm=%ld en=%d | "
        "CAN: tx=%lu rx=%lu | UART5_irq=%lu\r\n",
        (unsigned long)(g_system_status.uptime_ms / 1000),
        (double)g_system_status.servo_angle[0],
        (unsigned)g_system_status.ball_count,
        (long)g_system_status.gimbal_pos[0],
        (int)g_system_status.gimbal_speed[0],
        (int)g_system_status.gimbal_enabled[0],
        (long)g_system_status.gimbal_pos[1],
        (int)g_system_status.gimbal_speed[1],
        (int)g_system_status.gimbal_enabled[1],
        (long)g_system_status.fric_rpm[0],
        (int)g_system_status.fric_running[0],
        (long)g_system_status.fric_rpm[1],
        (int)g_system_status.fric_running[1],
        (unsigned long)(CAN_GetStats()->tx_count),
        (unsigned long)(CAN_GetStats()->rx_count),
        (unsigned long)g_system_status.uart5_irq_count
    );

    osMutexRelease(g_system_state_mutex);
}

void App_UpdateStatus(SystemStatus_t *status)
{
    if (status == NULL) return;
    osMutexAcquire(g_system_state_mutex, osWaitForever);
    memcpy(&g_system_status, status, sizeof(SystemStatus_t));
    osMutexRelease(g_system_state_mutex);
}

void App_ServoSetAngle(int angle)
{
    g_ServoPush.SetAngle(&g_ServoPush, (float)angle);
}

void App_IncrementBallCount(void)
{
    osMutexAcquire(g_system_state_mutex, osWaitForever);
    g_system_status.ball_count++;
    osMutexRelease(g_system_state_mutex);
}

/* ================================================================ */
/* ===== Debug 命令发送（由 USART1 ISR 调用）===== */
/* ================================================================ */
void DebugCmd_SendLine(const char *line)
{
    if (g_debug_cmd_queue == NULL || line == NULL) {
        return;
    }
    DebugCmdItem_t item;
    int len = strlen(line);
    if (len >= DEBUG_CMD_STR_LEN) {
        len = DEBUG_CMD_STR_LEN - 1;
    }
    memcpy(item.line, line, len);
    item.line[len] = '\0';
    (void)osMessageQueuePut(g_debug_cmd_queue, &item, 0, 0);
}
