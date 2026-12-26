/*
 * Runs the real motion and homing code with fake motors and endstops.
 *
 * Checks that rounding doesn't build up into a layer shift, that slow moves don't trip
 * the timeout, and that a failed homing stops the printer and turns the heaters off.
 */
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include "homing.h"
#include "motion.h"
#include "printer_config.h"
#include "qbc_globals.h"

GPIO_TypeDef port;
TIM_HandleTypeDef htim1, htim3, htim15, htim17;
QueueHandle_t xMotionQueue = (void *)1, xHotendQueue = (void *)2, xBedQueue = (void *)3;
SemaphoreHandle_t xMotionStateMutex, xMotionUpdateMutex, xMotionDoneSem = (void *)4, xHomingDoneSem = (void *)5;

static jmp_buf finished;
static uint32_t now_ms, end_ms, busy_until_ms;
static long a_steps, b_steps;
static MotionCommand_t next_command;
static int command_ready, moves_done, homings_done, motors_disabled, heater_off_commands;

uint32_t HAL_GetTick(void) { return now_ms; }
void vTaskDelay(uint32_t ms) { now_ms += ms; if (now_ms >= end_ms) longjmp(finished, 1); }

int xQueueReceive(QueueHandle_t queue, void *item, uint32_t wait)
{
    (void)queue; (void)wait;
    if (!command_ready) longjmp(finished, 1);
    memcpy(item, &next_command, sizeof(next_command));
    command_ready = 0;
    return pdTRUE;
}
int xQueueOverwrite(QueueHandle_t queue, const void *item) { (void)queue; (void)item; heater_off_commands++; return pdTRUE; }
int xSemaphoreTake(SemaphoreHandle_t sem, uint32_t wait) { (void)sem; (void)wait; return pdTRUE; }
int xSemaphoreGive(SemaphoreHandle_t sem)
{
    if (sem == xMotionDoneSem) moves_done++;
    if (sem == xHomingDoneSem) homings_done++;
    return pdTRUE;
}
void UARTDBG_Print(const char *fmt, ...) { (void)fmt; }

static void busy_for(uint32_t steps, uint32_t hz)
{
    uint32_t until = now_ms + (uint32_t)((1000.0 * steps) / hz);
    if (until > busy_until_ms) busy_until_ms = until;
}
void Stepper_Init(Stepper_t *s, TIM_HandleTypeDef *t, uint32_t c, GPIO_TypeDef *dp, uint16_t d, GPIO_TypeDef *ep,
                  uint16_t e, uint8_t low, uint32_t rev) { (void)s; (void)t; (void)c; (void)dp; (void)d; (void)ep; (void)e; (void)low; (void)rev; }
void Stepper_RegisterTimer(Stepper_t *s, TIM_HandleTypeDef *t, uint32_t c) { (void)s; (void)t; (void)c; }
void Stepper_Enable(Stepper_t *s, uint8_t on) { (void)s; if (!on) motors_disabled = 1; }
void Stepper_SetDir(Stepper_t *s, uint8_t dir) { s->dir = dir; }
void Stepper_Stop(Stepper_t *s) { (void)s; }
void Stepper_Jog(Stepper_t *s, uint32_t hz) { (void)s; (void)hz; }
void Stepper_Task(Stepper_t *s) { (void)s; }
void Stepper_SetAcceleration(Stepper_t *s, uint32_t a) { (void)s; (void)a; }
void Stepper_MoveSteps(Stepper_t *s, uint32_t n, uint32_t hz) { (void)s; busy_for(n, hz); }
void Stepper_MoveStepsSharedTimer(Stepper_t *a, uint32_t na, Stepper_t *b, uint32_t nb, uint32_t hz)
{
    a_steps += a->dir ? (long)na : -(long)na;
    b_steps += b->dir ? (long)nb : -(long)nb;
    busy_for(na > nb ? na : nb, hz);
}
uint8_t Stepper_IsDone(Stepper_t *s) { (void)s; return now_ms >= busy_until_ms; }

void Endstop_Init(Endstop_t *es, GPIO_TypeDef *p, uint16_t pin, uint8_t nc) { (void)es; (void)p; (void)pin; (void)nc; }
void Endstop_Update(Endstop_t *es) { (void)es; }
uint8_t Endstop_IsTriggered(Endstop_t *es) { (void)es; return 0U; }   /* A broken endstop */

static int check(const char *what, int ok)
{
    printf("  %s  %s\n", ok ? "PASS" : "FAIL", what);
    return ok ? 0 : 1;
}

static void run_task(MotionCommand_t cmd, uint32_t limit_ms)
{
    now_ms = busy_until_ms = 0U;
    moves_done = homings_done = motors_disabled = heater_off_commands = 0;
    end_ms = limit_ms;
    next_command = cmd;
    command_ready = 1;
    if (setjmp(finished) == 0) Motion_Task(NULL);
}

/* 100 layers of a boat-shaped outline: straight stern, curved bow in 0.1 to 2 mm segments. */
static double layer_shift_mm(void)
{
    static Stepper_t a, b, z, e;
    static Motion_t motion;
    static Config_t config;
    motion.motor_a = &a; motion.motor_b = &b; motion.motor_z = &z; motion.motor_e = &e;
    Motion_Config_Init(&config);
    Motors_Init(&motion, &config);
    motion.pos_x = 50.0f; motion.pos_y = 50.0f;
    a_steps = b_steps = 0;

    for (int layer = 0; layer < 100; layer++) {
        for (int i = 0; i <= 121; i++) {
            double t = i / 120.0;
            MotionCommand_t cmd = { 0 };
            cmd.Absolute = 1; cmd.xchk = 1; cmd.ychk = 1; cmd.speed_mm_s = 40.0f;
            cmd.x = (i <= 120) ? (float)(50.0 + 35.0 * sin(M_PI * t)) : 50.0f;
            cmd.y = (i <= 120) ? (float)(50.0 + 31.0 * t) : 50.0f;
            Motion_Move(&motion, &cmd);
            motion.pos_x = motion.target_x;
            motion.pos_y = motion.target_y;
        }
    }
    return hypot(a_steps + b_steps, a_steps - b_steps) / 2.0 / STEPS_PER_MM_XY;
}

int main(void)
{
    int failures = 0;

    double shift = layer_shift_mm();
    printf("Motion: %.3f mm of shift after 100 curved layers\n", shift);
    failures += check("rounding does not build up (under 0.05 mm)", shift < 0.05);

    MotionCommand_t lift = { 0 };
    lift.Absolute = 1; lift.zchk = 1; lift.z = 150.0f; lift.speed_mm_s = 10.0f; lift.state = MOTION_MOVE;
    run_task(lift, 120000U);
    failures += check("a 150 mm Z move (about 38 s) finishes without a fault", moves_done == 1 && !motors_disabled);

    MotionCommand_t home = { 0 };
    home.state = MOTION_HOME;
    run_task(home, 120000U);
    failures += check("failed homing stops the motors", motors_disabled && homings_done == 0);
    failures += check("failed homing turns both heaters off", heater_off_commands >= 2);
    failures += check("the faulted task still lets other tasks run", now_ms >= end_ms);
    return failures;
}
