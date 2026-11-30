/* Host stand-in for CMSIS-RTOS2, just enough for external/stm32_ekf's ekf_imp.c to compile.
 * The replay calls the filter's functions directly, so nothing here runs a task. */
#ifndef CMSIS_OS_H_
#define CMSIS_OS_H_

#include <stdint.h>

typedef void *osMessageQueueId_t;
typedef void *osThreadId_t;
typedef enum
{
    osOK    = 0,
    osError = -1
} osStatus_t;
typedef enum
{
    osPriorityBelowNormal  = 16,
    osPriorityBelowNormal1 = 17,
    osPriorityNormal       = 24,
    osPriorityAboveNormal  = 32
} osPriority_t;
typedef struct
{
    const char *name;
} osMessageQueueAttr_t;
typedef struct
{
    const char  *name;
    uint32_t     stack_size;
    osPriority_t priority;
} osThreadAttr_t;
typedef void (*osThreadFunc_t)(void *argument);

#define osWaitForever 0xFFFFFFFFU

osMessageQueueId_t osMessageQueueNew(uint32_t msg_count, uint32_t msg_size, const osMessageQueueAttr_t *attr);
osThreadId_t       osThreadNew(osThreadFunc_t func, void *argument, const osThreadAttr_t *attr);
osStatus_t         osMessageQueueGet(osMessageQueueId_t mq_id, void *msg_ptr, uint8_t *msg_prio, uint32_t timeout);
osStatus_t         osMessageQueuePut(osMessageQueueId_t mq_id, const void *msg_ptr, uint8_t msg_prio, uint32_t timeout);
uint32_t           osMessageQueueGetCount(osMessageQueueId_t mq_id);
osStatus_t         osDelay(uint32_t ticks);

#endif /* CMSIS_OS_H_ */
