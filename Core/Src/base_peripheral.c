/**
 * @file       base_peripheral.c
 * @brief      硬件外设抽象基类 — 实现文件
 */
#include "base_peripheral.h"
#include <string.h>

static const char *s_error_strings[] = {
    "OK",
    "Not initialized",
    "Invalid parameter",
    "Hardware failure",
    "Timeout",
};

/* ===== 基类公共 API 实现 ===== */

PeripheralStatus_t BasePeripheral_Init(Peripheral_t *dev)
{
    if (dev == NULL) {
        return PERIPH_ERR_NOT_INIT;
    }

    /* 创建互斥量保护该外设 */
    osMutexAttr_t mutex_attr = {
        .name = dev->name,
        .attr_bits = osMutexPrioInherit,
    };
    dev->mutex = osMutexNew(&mutex_attr);

    if (dev->mutex == NULL) {
        dev->state = PERIPH_STATE_ERROR;
        return PERIPH_ERR_HW_FAILURE;
    }

    dev->state = PERIPH_STATE_INIT;
    dev->error_count = 0;
    dev->last_error = PERIPH_OK;

    return PERIPH_OK;
}

PeripheralStatus_t BasePeripheral_DeInit(Peripheral_t *dev)
{
    if (dev == NULL) {
        return PERIPH_ERR_NOT_INIT;
    }

    if (dev->mutex != NULL) {
        osMutexDelete(dev->mutex);
        dev->mutex = NULL;
    }

    dev->state = PERIPH_STATE_NONE;
    return PERIPH_OK;
}

PeripheralState_t BasePeripheral_GetState(Peripheral_t *dev)
{
    if (dev == NULL) {
        return PERIPH_STATE_NONE;
    }
    return dev->state;
}

uint32_t BasePeripheral_GetError(Peripheral_t *dev)
{
    if (dev == NULL) {
        return PERIPH_ERR_NOT_INIT;
    }
    return dev->last_error;
}

PeripheralStatus_t BasePeripheral_SafeCall(
    Peripheral_t *dev,
    PeripheralStatus_t (*op)(Peripheral_t *dev)
)
{
    if (dev == NULL || op == NULL) {
        return PERIPH_ERR_INVALID_PARAM;
    }

    if (dev->state < PERIPH_STATE_INIT) {
        return PERIPH_ERR_NOT_INIT;
    }

    /* 进入临界区 — 获取互斥量 */
    osStatus_t os_ret = osMutexAcquire(dev->mutex, osWaitForever);
    if (os_ret != osOK) {
        return PERIPH_ERR_HW_FAILURE;
    }

    /* 调用具体操作 */
    PeripheralStatus_t ret = op(dev);

    /* 记录错误 */
    if (ret != PERIPH_OK) {
        dev->error_count++;
        dev->last_error = ret;
    }

    /* 释放互斥量 */
    osMutexRelease(dev->mutex);

    return ret;
}

const char* Peripheral_ErrorToString(PeripheralStatus_t err)
{
    if (err >= PERIPH_ERR_MAX) {
        return "Unknown error";
    }
    return s_error_strings[err];
}
