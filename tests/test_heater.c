/*
 * Runs the real Hotend_Task() against a simple thermal model.
 *
 * Checks that the hotend reaches a target, follows a new one, and turns off when a
 * print ends with M104 S0. The thermal model is a rough stand-in, so this proves the
 * control logic, not the temperature accuracy of the real hotend.
 */
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include "ddr_globals.h"
#include "heater.h"
#include "qbc_globals.h"

GPIO_TypeDef port;
TIM_HandleTypeDef htim16 = { 0, 19999U, 0U };
ADC_HandleTypeDef hadc1;
DDRGlobals DDRlo;
QueueHandle_t xHotendQueue = (void *)1;
SemaphoreHandle_t xHotendReadySem = (void *)2;
SemaphoreHandle_t xHeaterStateMutex = (void *)3;
void Hotend_Task(void *arg);

/* What the parser sends, and when. S200 twice is M104 followed by M109. */
static const struct { uint32_t at_ms; float target; } script[] = {
    { 1000U, 200.0f }, { 2000U, 200.0f }, { 200000U, 210.0f }, { 400000U, 0.0f },
};
#define SCRIPT_LEN (sizeof(script) / sizeof(script[0]))
#define END_MS 900000U

static jmp_buf finished;
static uint32_t now_ms;
static double temp_c = 25.0;
static size_t sent, received;
static double temp_at_200, temp_at_210;

uint32_t HAL_GetTick(void) { return now_ms; }

void vTaskDelay(uint32_t ms)
{
    double power = htim16.ccr / 20000.0;
    temp_c += (ms / 1000.0) * (power * 2.6 - (temp_c - 25.0) / 160.0);
    now_ms += ms;
    if (sent == received && sent < SCRIPT_LEN && now_ms >= script[sent].at_ms) sent++;
    if (now_ms == 199900U) temp_at_200 = temp_c;
    if (now_ms == 399900U) temp_at_210 = temp_c;
    if (now_ms >= END_MS) longjmp(finished, 1);
}

int xQueueReceive(QueueHandle_t queue, void *item, uint32_t wait)
{
    (void)queue;
    while (sent == received) {
        if (wait == 0U) return 0;
        vTaskDelay(100U);
    }
    Hotend_Command_t cmd = { 1U, script[received].target, HEATER_STATE_HEATING };
    memcpy(item, &cmd, sizeof(cmd));
    received++;
    return pdTRUE;
}

int xSemaphoreTake(SemaphoreHandle_t sem, uint32_t wait) { (void)wait; return sem != xHotendReadySem; }
int xSemaphoreGive(SemaphoreHandle_t sem) { (void)sem; return pdTRUE; }
void UARTDBG_Print(const char *fmt, ...) { (void)fmt; }
void Thermistor_Init(const Thermistor_Config_t *config) { (void)config; }
float Thermistor_ReadTemp(ADC_HandleTypeDef *adc) { (void)adc; return (float)temp_c; }
uint16_t Thermistor_GetLastADC(void) { return 2000U; }
Thermistor_Status_t Thermistor_GetLastStatus(void) { return THERMISTOR_STATUS_OK; }
const char *Thermistor_GetStatusText(Thermistor_Status_t status) { (void)status; return ""; }
float Thermistor_ADCToResistance(uint16_t adc) { (void)adc; return 0.0f; }
void Fan_On(Fan_t *fan) { (void)fan; }
void Fan_Off(Fan_t *fan) { (void)fan; }
uint8_t Fan_IsRunning(Fan_t *fan) { (void)fan; return 0U; }

static int check(const char *what, int ok)
{
    printf("  %s  %s\n", ok ? "PASS" : "FAIL", what);
    return ok ? 0 : 1;
}

int main(void)
{
    int failures = 0;
    if (setjmp(finished) == 0) Hotend_Task(NULL);

    printf("Hotend: %.1f C at 200, %.1f C at 210, %.1f C at the end\n", temp_at_200, temp_at_210, temp_c);
    failures += check("reaches a 200 C target (within 5 C)", fabs(temp_at_200 - 200.0) < 5.0);
    failures += check("follows a new 210 C target (within 5 C)", fabs(temp_at_210 - 210.0) < 5.0);
    failures += check("receives every command", received == SCRIPT_LEN);
    failures += check("M104 S0 turns the heater off", htim16.ccr == 0U && temp_c < 50.0);
    return failures;
}
