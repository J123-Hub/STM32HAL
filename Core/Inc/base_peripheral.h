/**
 * @file       base_peripheral.h
 * @brief      硬件外设抽象基类 — 所有外设模块的父类
 * @details    使用 C 语言模拟面向对象编程:
 *             - 基类结构体定义通用接口
 *             - 具体外设通过结构体嵌入方式"继承"
 *             - 函数指针模拟多态
 */
#ifndef BASE_PERIPHERAL_H
#define BASE_PERIPHERAL_H

#include "main.h"
#include "cmsis_os.h"

/* 外设类型枚举 */
typedef enum {
    PERIPH_TYPE_UART = 0,
    PERIPH_TYPE_PWM,
    PERIPH_TYPE_CAN,
    PERIPH_TYPE_MAX
} PeripheralType_t;

/* 外设状态枚举 */
typedef enum {
    PERIPH_STATE_NONE = 0,
    PERIPH_STATE_INIT,
    PERIPH_STATE_READY,
    PERIPH_STATE_RUNNING,
    PERIPH_STATE_ERROR,
    PERIPH_STATE_MAX
} PeripheralState_t;

/* 外设错误码 */
typedef enum {
    PERIPH_OK = 0,
    PERIPH_ERR_NOT_INIT,
    PERIPH_ERR_INVALID_PARAM,
    PERIPH_ERR_HW_FAILURE,
    PERIPH_ERR_TIMEOUT,
    PERIPH_ERR_MAX
} PeripheralStatus_t;

/* 前向声明 */
struct PeripheralOps;

/**
 * @brief 外设基类结构体 (相当于 C++ 中的基类)
 *        所有具体外设结构体的第一个成员必须是它，以实现"继承"
 */
typedef struct Peripheral {
    PeripheralType_t    type;           /* 外设类型 */
    PeripheralState_t   state;          /* 当前状态 */
    const char         *name;           /* 外设名称 */
    void               *hw_handle;      /* 底层 HAL 句柄指针 */
    const struct PeripheralOps *ops;     /* 操作函数表 (虚函数表) */
    osMutexId_t         mutex;           /* 保护该外设的互斥量 */
    uint32_t            error_count;     /* 错误计数 */
    uint32_t            last_error;      /* 最近一次错误码 */
} Peripheral_t;

/**
 * @brief 外设操作函数表 (相当于 C++ 中的纯虚函数)
 *        具体外设需要实现这些接口
 */
typedef struct PeripheralOps {
    PeripheralStatus_t (*init)   (Peripheral_t *dev);
    PeripheralStatus_t (*start)  (Peripheral_t *dev);
    PeripheralStatus_t (*stop)   (Peripheral_t *dev);
    PeripheralStatus_t (*reset)  (Peripheral_t *dev);
    PeripheralStatus_t (*deinit) (Peripheral_t *dev);
    PeripheralStatus_t (*write) (Peripheral_t *dev, void *data, uint16_t size);
    PeripheralStatus_t (*read)   (Peripheral_t *dev, void *data, uint16_t size);
    PeripheralStatus_t (*ioctl) (Peripheral_t *dev, uint32_t cmd, void *arg);
} PeripheralOps_t;

/* ===== 基类公共 API ===== */

/**
 * @brief  基类初始化 — 为所有外设创建互斥量
 */
PeripheralStatus_t BasePeripheral_Init(Peripheral_t *dev);

/**
 * @brief  基类去初始化
 */
PeripheralStatus_t BasePeripheral_DeInit(Peripheral_t *dev);

/**
 * @brief  获取外设状态
 */
PeripheralState_t BasePeripheral_GetState(Peripheral_t *dev);

/**
 * @brief  获取外设错误码
 */
uint32_t BasePeripheral_GetError(Peripheral_t *dev);

/**
 * @brief  线程安全地调用外设操作 (自动加锁)
 */
PeripheralStatus_t BasePeripheral_SafeCall(
    Peripheral_t *dev,
    PeripheralStatus_t (*op)(Peripheral_t *dev)
);

/**
 * @brief  将错误码转换为字符串
 */
const char* Peripheral_ErrorToString(PeripheralStatus_t err);

#endif /* BASE_PERIPHERAL_H */
