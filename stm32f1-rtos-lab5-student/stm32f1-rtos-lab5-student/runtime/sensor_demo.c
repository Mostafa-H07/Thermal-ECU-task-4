#include "sensor_demo.h"

#include <stdlib.h>
#include <string.h>

#include "Rcc.h"
#include "Usart.h"
#include "board.h"
#include "queue.h"
#include "task.h"

#define RX_QUEUE_LENGTH 64U
#define SENSOR_LINE_SIZE 24U
#define SENSOR_MAX 100UL

typedef struct {
    uint32_t generation;
    uint8_t byte;
} RxByte;

volatile uint32_t receivedPairs;
volatile ControlTrace controlTrace;

static QueueHandle_t rxBytes;
static QueueHandle_t latestPair;
static uint32_t rxGeneration;
static SensorDemo_LineHandler extraLineHandler;

static void ReceiveByteFromIsr(uint8 byte, boolean error)
{
    if (error) {
        ++rxGeneration;
        return;
    }

    const RxByte received = { .generation = rxGeneration, .byte = byte };
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    if (xQueueSendFromISR(rxBytes, &received, &higherPriorityTaskWoken) != pdPASS) {
        ++rxGeneration;
    }
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

static bool ParseSensorPair(const char *line, SensorPair *pair)
{
    if (strncmp(line, "SENSOR ", 7U) != 0) {
        return false;
    }

    const char *first = line + 7;
    if (*first < '0' || *first > '9') {
        return false;
    }
    char *end;
    const unsigned long a = strtoul(first, &end, 10);
    if (a > SENSOR_MAX || *end != ' ') {
        return false;
    }

    const char *second = end + 1;
    if (*second < '0' || *second > '9') {
        return false;
    }
    const unsigned long b = strtoul(second, &end, 10);
    if (b > SENSOR_MAX || *end != '\0') {
        return false;
    }

    *pair = (SensorPair){ .a = (int32_t)a, .b = (int32_t)b };
    return true;
}

static void ReceiveTask(void *argument)
{
    (void)argument;
    char line[SENSOR_LINE_SIZE];
    size_t length = 0;
    uint32_t generation = 0;
    bool discard = false;

    Usart1_EnableRxInterrupt(ReceiveByteFromIsr, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);

    for (;;) {
        RxByte received;
        if (xQueueReceive(rxBytes, &received, portMAX_DELAY) != pdPASS) {
            continue;
        }
        if (received.generation != generation) {
            /* A missing byte can change a number. Resume at a line boundary. */
            generation = received.generation;
            discard = true;
        }
        if (received.byte == '\n') {
            if (!discard) {
                if (length > 0 && line[length - 1] == '\r') {
                    --length;
                }
                line[length] = '\0';
                SensorPair pair;
                if (ParseSensorPair(line, &pair)) {
                    xQueueOverwrite(latestPair, &pair);
                    ++receivedPairs;
                } else if (extraLineHandler != NULL) {
                    (void)extraLineHandler(line);   /* Lab 5: DIAG commands. */
                }
            }
            length = 0;
            discard = false;
        } else if (!discard) {
            if (received.byte == '\0' || length == sizeof line - 1U) {
                discard = true;
            } else {
                line[length++] = (char)received.byte;
            }
        }
    }
}

void SensorDemo_init(TaskFunction_t controller)
{
    Rcc_Init();
    SystemCoreClockUpdate();
    NVIC_SetPriorityGrouping(0U);
    Panda_DisableBuzzer();

    Rcc_Enable(RCC_GPIOA);
    Gpio_Init(PANDA_RED1_PORT, PANDA_RED1_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_Init(PANDA_RED2_PORT, PANDA_RED2_PIN, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_WritePin(PANDA_RED1_PORT, PANDA_RED1_PIN, LOW);
    Gpio_WritePin(PANDA_RED2_PORT, PANDA_RED2_PIN, LOW);
    Usart1_Init();

    rxBytes = xQueueCreate(RX_QUEUE_LENGTH, sizeof(RxByte));
    latestPair = xQueueCreate(1U, sizeof(SensorPair));
    configASSERT(rxBytes != NULL && latestPair != NULL);

    const BaseType_t rxCreated = xTaskCreate(ReceiveTask, "SensorRx", 256U, NULL,
                                           tskIDLE_PRIORITY + 2U, NULL);
    const BaseType_t controlCreated = xTaskCreate(controller, "ThermalControl", 256U, NULL,
                                                tskIDLE_PRIORITY + 1U, NULL);
    configASSERT(rxCreated == pdPASS && controlCreated == pdPASS);
    /* Lab 5: main() adds the diagnostic tasks, then starts the scheduler. */
}

void SensorDemo_setLineHandler(SensorDemo_LineHandler handler)
{
    extraLineHandler = handler;
}

bool SensorDemo_latestPair(SensorPair *pair)
{
    return xQueuePeek(latestPair, pair, 0) == pdPASS;
}

bool SensorDemo_due(TickType_t now, TickType_t *lastRelease, TickType_t period)
{
    const TickType_t elapsed =(now - *lastRelease);
    if (elapsed < period) {
        return false;
    }
    /* Keep the original phase and skip missed slots after an overrun. */
    *lastRelease += (elapsed / period) * period;
    return true;
}

void SensorDemo_waitForNextPass(TickType_t *lastWake)
{
    const TickType_t period = pdMS_TO_TICKS(FILTER_PERIOD_MS);
    (void)SensorDemo_due(xTaskGetTickCount(), lastWake, period);
    (void)xTaskDelayUntil(lastWake, period);
}

void SensorDemo_recordFilter(SensorPair raw, SensorPair filtered)
{
    controlTrace.raw = raw;
    controlTrace.filtered = filtered;
    if (controlTrace.filterUpdates == 0U) {
        controlTrace.firstFiltered = filtered;
    }
    ++controlTrace.filterUpdates;
}

void SensorDemo_recordControl(SensorPair filtered)
{
    controlTrace.aboveThreshold = filtered.a >= TEMPERATURE_THRESHOLD || filtered.b >= TEMPERATURE_THRESHOLD;
    ++controlTrace.controlUpdates;
}

void SensorDemo_heartbeat(TickType_t now)
{
    static TickType_t previousToggle;
    const TickType_t gap = (TickType_t)(now - previousToggle);
    if (controlTrace.heartbeatToggles != 0U && gap > controlTrace.maxHeartbeatGapTicks) {
        controlTrace.maxHeartbeatGapTicks = gap;
    }
    previousToggle = now;
    Gpio_TogglePin(PANDA_RED1_PORT, PANDA_RED1_PIN);
    ++controlTrace.heartbeatToggles;
}

void SensorDemo_setTestLed(bool on)
{
    Gpio_WritePin(PANDA_RED2_PORT, PANDA_RED2_PIN, on ? HIGH : LOW);
    controlTrace.testLedOn = on;
}

void vApplicationMallocFailedHook(void)
{
    configASSERT(0);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *taskName)
{
    (void)task;
    (void)taskName;
    configASSERT(0);
}
