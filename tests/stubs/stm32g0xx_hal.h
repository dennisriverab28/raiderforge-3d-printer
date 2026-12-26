/* Just enough of the STM32 HAL to compile the firmware logic on a computer. */
#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct { void *Instance; uint32_t arr, ccr; } TIM_HandleTypeDef;
typedef struct { int unused; } ADC_HandleTypeDef, GPIO_TypeDef, UART_HandleTypeDef, SPI_HandleTypeDef;
typedef int GPIO_PinState;

#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define __HAL_TIM_GET_AUTORELOAD(h)     ((h)->arr)
#define __HAL_TIM_SET_COMPARE(h, ch, v) ((h)->ccr = (v))
#define HAL_TIM_PWM_Start(h, ch)        ((void)0)

extern GPIO_TypeDef port;
#define GPIOA (&port)
#define GPIOB (&port)
#define GPIOC (&port)
#define GPIOD (&port)
#define GPIOF (&port)
#define GPIO_PIN_0 0x0001U
#define GPIO_PIN_1 0x0002U
#define GPIO_PIN_2 0x0004U
#define GPIO_PIN_3 0x0008U
#define GPIO_PIN_4 0x0010U
#define GPIO_PIN_5 0x0020U
#define GPIO_PIN_6 0x0040U
#define GPIO_PIN_7 0x0080U
#define GPIO_PIN_8 0x0100U
#define GPIO_PIN_9 0x0200U
#define GPIO_PIN_10 0x0400U
#define GPIO_PIN_11 0x0800U
#define GPIO_PIN_12 0x1000U
#define GPIO_PIN_13 0x2000U
#define GPIO_PIN_14 0x4000U
#define GPIO_PIN_15 0x8000U

uint32_t HAL_GetTick(void);
