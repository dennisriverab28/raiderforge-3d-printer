/* Fake FreeRTOS calls. Each test decides what they do. */
#pragma once
#include <stdint.h>

typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
typedef void *TaskHandle_t;
typedef long BaseType_t;

#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0xFFFFFFFFU
#define pdMS_TO_TICKS(ms) (ms)
#define taskSCHEDULER_RUNNING 2

void vTaskDelay(uint32_t ms);
int xTaskGetSchedulerState(void);
int xQueueReceive(QueueHandle_t queue, void *item, uint32_t wait);
int xQueueOverwrite(QueueHandle_t queue, const void *item);
int xSemaphoreTake(SemaphoreHandle_t sem, uint32_t wait);
int xSemaphoreGive(SemaphoreHandle_t sem);
