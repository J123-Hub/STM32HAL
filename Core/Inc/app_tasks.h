/**
 * @file       app_tasks.h
 * @brief      FreeRTOS 任务与 IPC 通信层
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   任务架构:
 *     Task_ControlLogic — CAN 电机直接控制 (USART1 命令解析)
 *     Task_Servo        — PWM 舵机控制 (TIM4)
 *     Task_Motor        — CAN 电机命令分发 (g_cmd_queue)
 *     Task_Monitor      — 系统状态监控
 * ═══════════════════════════════════════════════════════════════════════
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "cmsis_os.h"
#include "can_stepper.h"
#include "pwm_servo.h"
#include <stdint.h>
#include <stdbool.h>

/* ===== 任务优先级 ===== */
#define TASK_PRIORITY_CONTROL   (osPriorityAboveNormal)
#define TASK_PRIORITY_MOTOR    (osPriorityHigh - 1)
#define TASK_PRIORITY_SERVO    (osPriorityAboveNormal)
#define TASK_PRIORITY_MONITOR  (osPriorityBelowNormal)
#define TASK_PRIORITY_SCREEN   (osPriorityLow)
#define TASK_PRIORITY_ESP      (osPriorityHigh)

/* ===== 舵机通道 ===== */
typedef enum {
    SERVO_CHANNEL_PUSH = 0,
    SERVO_CHANNEL_GATE,
    SERVO_CHANNEL_MODE,
    SERVO_CHANNEL_SPARE,
} ServoChannel_t;

/* ===== 任务栈大小 ===== */
#define TASK_STACK_SIZE_MOTOR     (512 * 4)
#define TASK_STACK_SIZE_CONTROL   (512 * 4)
#define TASK_STACK_SIZE_SERVO     (256 * 4)
#define TASK_STACK_SIZE_MONITOR   (256 * 4)
#define TASK_STACK_SIZE_SCREEN    (256 * 4)
#define TASK_STACK_SIZE_ESP       (512 * 4)

/* ===== IPC 消息队列长度 ===== */
#define CMD_QUEUE_LENGTH    32

/* ===== 命令来源 ===== */
typedef enum {
    CMD_SOURCE_NONE = 0,
    CMD_SOURCE_UART,
    CMD_SOURCE_CAN,
    CMD_SOURCE_INTERNAL,
    CMD_SOURCE_MAX
} CmdSource_t;

/* ===== 命令类型 ===== */
typedef enum {
    CMD_TYPE_NOP = 0,
    CMD_TYPE_SERVO_MOVE,
    CMD_TYPE_SERVO_MOVE_SMOOTH,
    CMD_TYPE_SERVO_STOP,
    CMD_TYPE_EMERGENCY_STOP,
    CMD_TYPE_STATUS_QUERY,
    CMD_TYPE_SYSTEM_INIT,
    CMD_TYPE_MAX
} CommandType_t;

/* ===== 统一命令结构体 ===== */
typedef struct {
    CommandType_t  type;
    CmdSource_t    source;
    uint32_t       timestamp;

    union {
        struct {
            ServoChannel_t channel;
            int            angle;
            bool           smooth;
        } servo;

        struct {
            bool include_servo;
            bool include_gimbal;
            bool include_fric;
        } status_query;
    } params;
} Command_t;

/* ===== 系统状态结构体 ===== */
typedef struct {
    int   servo_angle[4];

    int32_t gimbal_pos[3];
    int32_t gimbal_speed[3];
    bool    gimbal_enabled[3];
    bool    gimbal_moving[3];

    int32_t fric_rpm[2];
    bool    fric_running[2];

    uint32_t can_tx_count;
    uint32_t can_rx_count;
    uint32_t uptime_ms;
    uint16_t ball_count;  /**< 发球计数 (由 App_IncrementBallCount 累加，PA0 清零) */
    volatile uint32_t uart5_irq_count; /**< UART5 中断触发计数，用于调试串口屏通信 */
} SystemStatus_t;

/* ===== 任务句柄声明 ===== */
extern osThreadId_t g_task_vision_handle;
extern osThreadId_t g_task_servo_handle;
extern osThreadId_t g_task_motor_handle;
extern osThreadId_t g_task_monitor_handle;
extern osThreadId_t g_task_control_handle;
extern osThreadId_t g_task_screen_handle;
extern osThreadId_t g_task_esp_handle;

/* ===== IPC 对象声明 ===== */
extern osMessageQueueId_t g_cmd_queue;

/* ===== 全局舵机单例 ===== */
extern Servo_t g_ServoPush;

/* ===== 系统状态 ===== */
extern osMutexId_t g_system_state_mutex;
extern SystemStatus_t g_system_status;

/* ===== Debug 命令队列（USART1 ISR → Task_ControlLogic）===== */
extern osMessageQueueId_t g_debug_cmd_queue;
#define DEBUG_CMD_QUEUE_SIZE 8
#define DEBUG_CMD_STR_LEN 64
typedef struct {
    char line[DEBUG_CMD_STR_LEN];
} DebugCmdItem_t;
void DebugCmd_SendLine(const char *line);

/* ===== 任务入口 ===== */
void Task_Servo(void *argument);
void Task_Motor(void *argument);
void Task_Monitor(void *argument);
void Task_ControlLogic_Entry(void *argument);
void Task_Screen(void *argument);
void StartTask_ESP8266(void *argument);

/* ===== IPC 辅助函数 ===== */
bool App_SendCommand(Command_t *cmd, uint32_t timeout_ms);
bool App_RecvCommand(Command_t *cmd, uint32_t timeout_ms);
void App_EmergencyStop(void);
void App_PrintStatus(void);
void App_UpdateStatus(SystemStatus_t *status);

/**
 * @brief  内部: 发送舵机角度命令
 */
void App_ServoSetAngle(int angle);

/**
 * @brief  将发球计数加一 (在推球动作完成后调用)
 */
void App_IncrementBallCount(void);

#endif /* APP_TASKS_H */
