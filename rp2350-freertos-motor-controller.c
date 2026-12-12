/**
 * @file    rp2350-freertos-motor-controller.c
 * @brief   Distance-driven LED and DC motor control on FreeRTOS.
 *
 * Target:  Raspberry Pi Pico 2 W (RP2350, Cortex-M33)
 * Sensor:  HC-SR04 ultrasonic rangefinder
 * Driver:  L298N (HW-093 module), channel A
 *
 * Tasks:
 *   Sensor     (prio 3) - measures distance every 60 ms, posts to queue
 *   PWM_Ctrl   (prio 2) - selects mode, drives LED / motor PWM
 *   UART_Diag  (prio 1) - prints system status once per second
 */

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* ========================================================================== */
/*  Pin assignment                                                            */
/* ========================================================================== */

#define PIN_TRIG                2u      /* HC-SR04 Trig                      */
#define PIN_ECHO                3u      /* HC-SR04 Echo (1.2k/2k divider)    */
#define PIN_LED_PWM             15u     /* LED via 100 R                     */
#define PIN_MOTOR_ENA           16u     /* L298N ENA (speed PWM)             */
#define PIN_MOTOR_INA           17u     /* L298N INA (direction)             */
#define PIN_MOTOR_INB           18u     /* L298N INB (direction)             */

/* ========================================================================== */
/*  Configuration                                                             */
/* ========================================================================== */

/* PWM: 150 MHz / 150 = 1 MHz counter, wrap 999 -> 1 kHz */
#define PWM_CLK_DIV             150.0f
#define PWM_WRAP_VALUE          999u

#define DIST_MIN_CM             3.0f
#define DIST_MAX_CM             400.0f
#define DIST_LED_MAX_CM         100.0f
#define DIST_MODE_THRESH_CM     30.0f
#define DIST_HYST_CM            2.0f

#define ECHO_TIMEOUT_US         30000u
#define SENSOR_PERIOD_MS        60u
#define CTRL_TIMEOUT_MS         200u
#define SENSOR_ERR_LIMIT        3u
#define DIAG_PERIOD_MS          1000u

#define MOTOR_MIN_PWM_PCT       30.0f   /* lowest duty that starts the motor */

#define SENSOR_QUEUE_LEN        5u

#define SENSOR_TASK_PRIO        3u
#define CTRL_TASK_PRIO          2u
#define DIAG_TASK_PRIO          1u

#define SENSOR_TASK_STACK       256u
#define CTRL_TASK_STACK         256u
#define DIAG_TASK_STACK         512u

/* ========================================================================== */
/*  Types                                                                     */
/* ========================================================================== */

typedef enum
{
    MODE_SAFE_ERROR = 0,
    MODE_MAIN_LED,
    MODE_EXTRA_MOTOR
} SystemMode_t;

typedef struct
{
    uint32_t sampleId;
    float    distanceCm;
    bool     isValid;
} SensorData_t;

typedef struct
{
    uint32_t     sampleId;
    uint32_t     queueWaiting;
    float        lastDistanceCm;
    bool         sensorOk;
    SystemMode_t mode;
    uint8_t      pwmPercent;
} SystemStatus_t;

/* ========================================================================== */
/*  Shared state                                                              */
/* ========================================================================== */

static QueueHandle_t xSensorQueue = NULL;

/* Written by PWM_Ctrl, read by UART_Diag; guarded by critical sections. */
static volatile SystemStatus_t g_sysStatus = {0u, 0u, 0.0f, false, MODE_SAFE_ERROR, 0u};

/* Queue statistics */
static volatile uint32_t g_txCount   = 0u;
static volatile uint32_t g_txDropped = 0u;
static volatile uint32_t g_rxCount   = 0u;

/* ========================================================================== */
/*  Prototypes                                                                */
/* ========================================================================== */

static void  prvHardwareInit(void);
static void  prvSetPwmDuty(uint gpio, uint8_t dutyPercent);
static void  prvMotorStop(void);
static float prvMeasureDistanceCm(bool *pValid);
static void  prvFatalError(void);

static void vSensorTask(void *pvParameters);
static void vPwmControlTask(void *pvParameters);
static void vDiagTask(void *pvParameters);

/* ========================================================================== */
/*  Entry point                                                               */
/* ========================================================================== */

int main(void)
{
    stdio_init_all();
    prvHardwareInit();

    xSensorQueue = xQueueCreate(SENSOR_QUEUE_LEN, sizeof(SensorData_t));
    if (xSensorQueue == NULL)
    {
        prvFatalError();
    }

    if (xTaskCreate(vSensorTask, "Sensor", SENSOR_TASK_STACK, NULL,
                    SENSOR_TASK_PRIO, NULL) != pdPASS)
    {
        prvFatalError();
    }

    if (xTaskCreate(vPwmControlTask, "PWM_Ctrl", CTRL_TASK_STACK, NULL,
                    CTRL_TASK_PRIO, NULL) != pdPASS)
    {
        prvFatalError();
    }

    if (xTaskCreate(vDiagTask, "UART_Diag", DIAG_TASK_STACK, NULL,
                    DIAG_TASK_PRIO, NULL) != pdPASS)
    {
        prvFatalError();
    }

    vTaskStartScheduler();

    /* Reached only if the scheduler failed to start. */
    prvFatalError();
    return 0;
}

/* ========================================================================== */
/*  Hardware                                                                  */
/* ========================================================================== */

/**
 * @brief Configure GPIO and PWM. All outputs start in a safe (off) state.
 */
static void prvHardwareInit(void)
{
    pwm_config cfg;
    uint       sliceLed;
    uint       sliceMotor;

    gpio_init(PIN_TRIG);
    gpio_set_dir(PIN_TRIG, GPIO_OUT);
    gpio_put(PIN_TRIG, 0);

    gpio_init(PIN_ECHO);
    gpio_set_dir(PIN_ECHO, GPIO_IN);
    gpio_disable_pulls(PIN_ECHO);

    gpio_init(PIN_MOTOR_INA);
    gpio_set_dir(PIN_MOTOR_INA, GPIO_OUT);
    gpio_put(PIN_MOTOR_INA, 0);

    gpio_init(PIN_MOTOR_INB);
    gpio_set_dir(PIN_MOTOR_INB, GPIO_OUT);
    gpio_put(PIN_MOTOR_INB, 0);

    gpio_set_function(PIN_LED_PWM, GPIO_FUNC_PWM);
    gpio_set_function(PIN_MOTOR_ENA, GPIO_FUNC_PWM);

    cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, PWM_CLK_DIV);
    pwm_config_set_wrap(&cfg, PWM_WRAP_VALUE);

    sliceLed = pwm_gpio_to_slice_num(PIN_LED_PWM);
    pwm_init(sliceLed, &cfg, true);

    sliceMotor = pwm_gpio_to_slice_num(PIN_MOTOR_ENA);
    if (sliceMotor != sliceLed)
    {
        pwm_init(sliceMotor, &cfg, true);
    }

    prvSetPwmDuty(PIN_LED_PWM, 0u);
    prvSetPwmDuty(PIN_MOTOR_ENA, 0u);
}

/**
 * @brief Set PWM duty cycle on a GPIO.
 * @param gpio         PWM-capable pin.
 * @param dutyPercent  Duty cycle, 0..100 (clamped).
 */
static void prvSetPwmDuty(uint gpio, uint8_t dutyPercent)
{
    uint16_t level;

    if (dutyPercent > 100u)
    {
        dutyPercent = 100u;
    }

    level = (uint16_t)(((uint32_t)dutyPercent * (PWM_WRAP_VALUE + 1u)) / 100u);
    pwm_set_gpio_level(gpio, level);
}

/**
 * @brief Stop the motor (ENA = 0, INA = INB = 0, coast).
 */
static void prvMotorStop(void)
{
    prvSetPwmDuty(PIN_MOTOR_ENA, 0u);
    gpio_put(PIN_MOTOR_INA, 0);
    gpio_put(PIN_MOTOR_INB, 0);
}

/**
 * @brief  Perform one HC-SR04 measurement.
 * @param  pValid  Set to true if the result is within the valid range.
 * @return Distance in cm, or -1.0f on timeout / out-of-range.
 */
static float prvMeasureDistanceCm(bool *pValid)
{
    uint64_t waitStart;
    uint64_t pulseStart;
    uint64_t pulseDuration;
    float    distance;

    *pValid = false;

    /* Make sure the previous echo has finished. */
    waitStart = time_us_64();
    while (gpio_get(PIN_ECHO))
    {
        if ((time_us_64() - waitStart) > ECHO_TIMEOUT_US)
        {
            return -1.0f;
        }
    }

    /* 10 us trigger pulse */
    gpio_put(PIN_TRIG, 0);
    busy_wait_us_32(2);
    gpio_put(PIN_TRIG, 1);
    busy_wait_us_32(10);
    gpio_put(PIN_TRIG, 0);

    /* Wait for echo rising edge */
    waitStart = time_us_64();
    while (!gpio_get(PIN_ECHO))
    {
        if ((time_us_64() - waitStart) > ECHO_TIMEOUT_US)
        {
            return -1.0f;
        }
    }

    /* Measure echo pulse width */
    pulseStart = time_us_64();
    while (gpio_get(PIN_ECHO))
    {
        if ((time_us_64() - pulseStart) > ECHO_TIMEOUT_US)
        {
            return -1.0f;
        }
    }
    pulseDuration = time_us_64() - pulseStart;

    /* Speed of sound 0.0343 cm/us, round trip */
    distance = ((float)pulseDuration * 0.0343f) / 2.0f;

    if ((distance >= DIST_MIN_CM) && (distance <= DIST_MAX_CM))
    {
        *pValid = true;
        return distance;
    }

    return -1.0f;
}

/* ========================================================================== */
/*  Tasks                                                                     */
/* ========================================================================== */

/**
 * @brief Periodically measure distance and post every result to the queue.
 */
static void vSensorTask(void *pvParameters)
{
    TickType_t   lastWakeTime;
    SensorData_t txData;
    uint32_t     sampleCounter = 0u;

    (void)pvParameters;
    lastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        txData.sampleId   = ++sampleCounter;
        txData.distanceCm = prvMeasureDistanceCm(&txData.isValid);

        if (xQueueSend(xSensorQueue, &txData, 0) == pdPASS)
        {
            g_txCount++;
        }
        else
        {
            g_txDropped++;
        }

        /* After a timeout, don't try to catch up on missed periods. */
        if (!txData.isValid)
        {
            lastWakeTime = xTaskGetTickCount();
        }

        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

/**
 * @brief Consume measurements, select the operating mode and drive outputs.
 *
 *  >= 30 cm  MAIN_LED     LED 0..100 % (100 cm .. 30 cm)
 *  <  30 cm  EXTRA_MOTOR  motor 30..100 % (30 cm .. 3 cm), LED fully on
 *  fault     SAFE_ERROR   all outputs off
 *
 * The threshold uses +/- DIST_HYST_CM hysteresis.
 */
static void vPwmControlTask(void *pvParameters)
{
    SensorData_t rxData;
    SystemMode_t currentMode = MODE_SAFE_ERROR;
    uint8_t      duty        = 0u;
    uint8_t      errCount    = 0u;

    (void)pvParameters;

    for (;;)
    {
        if (xQueueReceive(xSensorQueue, &rxData, pdMS_TO_TICKS(CTRL_TIMEOUT_MS)) != pdPASS)
        {
            /* No data from the sensor task */
            currentMode = MODE_SAFE_ERROR;
            duty        = 0u;
            prvMotorStop();
            prvSetPwmDuty(PIN_LED_PWM, 0u);

            taskENTER_CRITICAL();
            g_sysStatus.sensorOk   = false;
            g_sysStatus.mode       = MODE_SAFE_ERROR;
            g_sysStatus.pwmPercent = 0u;
            taskEXIT_CRITICAL();
            continue;
        }

        g_rxCount++;

        if (!rxData.isValid)
        {
            /* Ignore isolated glitches; fail safe after repeated errors. */
            if (errCount < SENSOR_ERR_LIMIT)
            {
                errCount++;
            }

            if (errCount >= SENSOR_ERR_LIMIT)
            {
                currentMode = MODE_SAFE_ERROR;
                duty        = 0u;
                prvMotorStop();
                prvSetPwmDuty(PIN_LED_PWM, 0u);
            }
        }
        else
        {
            bool  motorMode;
            float ratio;

            errCount = 0u;

            if (currentMode == MODE_EXTRA_MOTOR)
            {
                motorMode = (rxData.distanceCm < (DIST_MODE_THRESH_CM + DIST_HYST_CM));
            }
            else
            {
                motorMode = (rxData.distanceCm < (DIST_MODE_THRESH_CM - DIST_HYST_CM));
            }

            if (!motorMode)
            {
                currentMode = MODE_MAIN_LED;
                prvMotorStop();

                ratio = (DIST_LED_MAX_CM - rxData.distanceCm) /
                        (DIST_LED_MAX_CM - DIST_MODE_THRESH_CM);
                if (ratio < 0.0f) ratio = 0.0f;
                if (ratio > 1.0f) ratio = 1.0f;

                duty = (uint8_t)(ratio * 100.0f);
                prvSetPwmDuty(PIN_LED_PWM, duty);
            }
            else
            {
                currentMode = MODE_EXTRA_MOTOR;

                gpio_put(PIN_MOTOR_INA, 1);
                gpio_put(PIN_MOTOR_INB, 0);

                ratio = (DIST_MODE_THRESH_CM - rxData.distanceCm) /
                        (DIST_MODE_THRESH_CM - DIST_MIN_CM);
                if (ratio < 0.0f) ratio = 0.0f;
                if (ratio > 1.0f) ratio = 1.0f;

                duty = (uint8_t)(MOTOR_MIN_PWM_PCT + ratio * (100.0f - MOTOR_MIN_PWM_PCT));

                prvSetPwmDuty(PIN_MOTOR_ENA, duty);
                prvSetPwmDuty(PIN_LED_PWM, 100u);
            }
        }

        taskENTER_CRITICAL();
        g_sysStatus.sampleId     = rxData.sampleId;
        g_sysStatus.queueWaiting = (uint32_t)uxQueueMessagesWaiting(xSensorQueue);
        if (rxData.isValid)
        {
            g_sysStatus.lastDistanceCm = rxData.distanceCm;
        }
        g_sysStatus.sensorOk   = (currentMode != MODE_SAFE_ERROR);
        g_sysStatus.mode       = currentMode;
        g_sysStatus.pwmPercent = duty;
        taskEXIT_CRITICAL();
    }
}

/**
 * @brief Print a snapshot of the system state once per second.
 */
static void vDiagTask(void *pvParameters)
{
    TickType_t     lastWakeTime;
    SystemStatus_t status;
    const char    *modeStr;
    uint32_t       tx;
    uint32_t       rx;
    uint32_t       drop;
    int            ina;
    int            inb;

    (void)pvParameters;
    lastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        taskENTER_CRITICAL();
        status = g_sysStatus;
        tx     = g_txCount;
        rx     = g_rxCount;
        drop   = g_txDropped;
        taskEXIT_CRITICAL();

        ina = gpio_get(PIN_MOTOR_INA) ? 1 : 0;
        inb = gpio_get(PIN_MOTOR_INB) ? 1 : 0;

        switch (status.mode)
        {
            case MODE_MAIN_LED:    modeStr = "MAIN_LED";    break;
            case MODE_EXTRA_MOTOR: modeStr = "EXTRA_MOTOR"; break;
            default:               modeStr = "SAFE_ERROR";  break;
        }

        if (status.sensorOk)
        {
            printf("[DIAG] TX=%lu RX=%lu DROP=%lu in_q=%lu | Msg #%lu | "
                   "Dist: %5.1f cm (Thr %.0f+/-%.0f) | Mode: %-11s | "
                   "PWM: %3u%% | INA=%d INB=%d\r\n",
                   (unsigned long)tx, (unsigned long)rx, (unsigned long)drop,
                   (unsigned long)status.queueWaiting,
                   (unsigned long)status.sampleId,
                   status.lastDistanceCm, DIST_MODE_THRESH_CM, DIST_HYST_CM,
                   modeStr, status.pwmPercent, ina, inb);
        }
        else
        {
            printf("[DIAG] TX=%lu RX=%lu DROP=%lu in_q=%lu | Msg #%lu | "
                   "Dist: ERR   | Mode: %-11s | "
                   "PWM: %3u%% | INA=%d INB=%d\r\n",
                   (unsigned long)tx, (unsigned long)rx, (unsigned long)drop,
                   (unsigned long)status.queueWaiting,
                   (unsigned long)status.sampleId,
                   modeStr, status.pwmPercent, ina, inb);
        }

        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(DIAG_PERIOD_MS));
    }
}

/* ========================================================================== */
/*  Error handling                                                            */
/* ========================================================================== */

static void prvFatalError(void)
{
    portDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    prvFatalError();
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    prvFatalError();
}