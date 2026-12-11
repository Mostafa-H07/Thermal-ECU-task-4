/* UART output and the DIAG commands.
 *
 * Task 4 (pipeline variants): the Telemetry task is the only caller of the
 * output functions here. It sends one line per ring record,
 *   D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs>
 * (about 35 bytes, about 3 ms at 115200 baud, busy-waiting), and once per
 * second one S line with all counters. DIAG SLOW <ms> is applied by
 * Telemetry before each D line, so it now slows the consumer, not DiagProc.
 *
 * Polling variant: the polling task still prints the lab D line itself
 * (DiagConsole_SendSummary, DIAG SLOW included).
 *
 * Command replies (ACK / ERR) are queued by the SensorRx task and sent by
 * the one task that owns the UART, so only one task ever writes to it. */
#include "diag.h"

#include <stdlib.h>
#include <string.h>

#include "CycleCounter.h"
#include "Usart.h"
#include "diag_config.h"
#include "telemetry.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#define REPLY_LENGTH 40U
#define LINE_LENGTH  64U    /* D line: at most 49 chars + NUL. */
#define STATUS_LENGTH 352U  /* S line: at most ~330 chars + NUL. */

typedef struct {
    char text[REPLY_LENGTH];
} Reply;

static QueueHandle_t replies;

/* ---- Tiny formatter (no printf: small, fast and predictable) ---------- */
typedef struct {
    char *buffer;
    size_t used;
    size_t size;
} Line;

static void Put(Line *line, const char *text)
{
    while (*text != '\0' && line->used + 1U < line->size) {
        line->buffer[line->used++] = *text++;
    }
    line->buffer[line->used] = '\0';
}

static void PutU32(Line *line, uint32_t value)
{
    char digits[11];
    size_t n = 0;
    do {
        digits[n++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    char text[11];
    for (size_t i = 0; i < n; ++i) {
        text[i] = digits[n - 1U - i];
    }
    text[n] = '\0';
    Put(line, text);
}

/* " key=value": one S-line field. */
static void PutKey(Line *line, const char *key, uint32_t value)
{
    Put(line, " ");
    Put(line, key);
    Put(line, "=");
    PutU32(line, value);
}

/* Blocking send: Usart1_TransmitByte busy-waits about 87 us per byte. */
static void Send(const char *text)
{
    while (*text != '\0') {
        if (Usart1_TransmitByte((uint8)*text) == Tx_OK) {
            ++text;
        }
    }
}

/* ---- Output ------------------------------------------------------------ */
void DiagConsole_Init(void)
{
    replies = xQueueCreate(4U, sizeof(Reply));
    configASSERT(replies != NULL);
}

void DiagConsole_SendSummary(const DiagSummary *summary)
{
    const uint32_t start = CycleCounter_Now();

    if (diagTrace.slowMs != 0U) {
        /* Injected slow consumer (command DIAG SLOW <ms>). It blocks
         * instead of spinning, so the other tasks keep running. */
        vTaskDelay(pdMS_TO_TICKS(diagTrace.slowMs));
    }

    char text[LINE_LENGTH];
    Line line = { text, 0, sizeof text };
    Put(&line, "D,");
    PutU32(&line, summary->min);
    Put(&line, ",");
    PutU32(&line, summary->max);
    Put(&line, ",");
    PutU32(&line, summary->avg);
    Put(&line, ",");
    PutU32(&line, summary->rateHz);
    Put(&line, "\r\n");
    Send(text);

    const uint32_t us = CycleCounter_ToUs(CycleCounter_Now() - start);
    if (us > diagTrace.maxPrintUs) {
        diagTrace.maxPrintUs = us;
    }
}

void DiagConsole_SendRecord(uint32_t seq, const DiagSummary *summary, uint32_t ageUs)
{
    char text[LINE_LENGTH];
    Line line = { text, 0, sizeof text };
    Put(&line, "D,");
    PutU32(&line, seq);
    Put(&line, ",");
    PutU32(&line, summary->min);
    Put(&line, ",");
    PutU32(&line, summary->max);
    Put(&line, ",");
    PutU32(&line, summary->avg);
    Put(&line, ",");
    PutU32(&line, summary->rateHz);
    Put(&line, ",");
    PutU32(&line, ageUs);
    Put(&line, "\r\n");
    Send(text);
}

void DiagConsole_SendStatus(const DiagStatus *st)
{
    char text[STATUS_LENGTH];
    Line line = { text, 0, sizeof text };
    Put(&line, "S ");
    Put(&line, st->variant);
    Put(&line, st->clkHse ? " clk=HSE" : " clk=HSI");
    PutKey(&line, "rate", st->rateHz);
    PutKey(&line, "prod", st->prod);
    PutKey(&line, "cons", st->cons);
    PutKey(&line, "occ", st->occ);
    PutKey(&line, "hw", st->hw);
    PutKey(&line, "ovf", st->ovf);
    PutKey(&line, "dmaovr", st->dmaovr);
    PutKey(&line, "disc", st->disc);
    PutKey(&line, "skip", st->skip);
    PutKey(&line, "own", st->own);
    PutKey(&line, "miss", st->miss);
    PutKey(&line, "dup", st->dup);
    PutKey(&line, "age", st->ageUs);
    PutKey(&line, "cb", st->cbUs);
    PutKey(&line, "lat", st->latUs);
    PutKey(&line, "proc", st->procUs);
    PutKey(&line, "meas", st->measHz);
    PutKey(&line, "gapmin", st->gapMinUs);
    PutKey(&line, "gapmax", st->gapMaxUs);   /* Must stay the last key. */
    Put(&line, "\r\n");
    Send(text);
}

void DiagConsole_SendReplies(void)
{
    Reply reply;
    while (xQueueReceive(replies, &reply, 0) == pdPASS) {
        Send(reply.text);
    }
}

/* ---- DIAG commands (run in the SensorRx task) ------------------------- */
static void QueueReply(const char *first, const char *second)
{
    Reply reply;
    Line line = { reply.text, 0, sizeof reply.text };
    Put(&line, first);
    Put(&line, second);
    Put(&line, "\r\n");
    (void)xQueueSend(replies, &reply, 0);  /* Drop if 4 are already waiting. */
}

static bool ParseNumber(const char *text, uint32_t limit, uint32_t *value)
{
    if (*text < '0' || *text > '9') {
        return false;
    }
    char *end;
    const unsigned long v = strtoul(text, &end, 10);
    if (*end != '\0' || v > limit) {
        return false;
    }
    *value = (uint32_t)v;
    return true;
}

bool DiagConsole_HandleLine(const char *line)
{
    if (strncmp(line, "DIAG ", 5U) != 0) {
        return false;
    }
    const char *cmd = line + 5;
    uint32_t value;

    if (strcmp(cmd, "ON") == 0) {
        DiagAcq_SetEnabled(true);
    } else if (strcmp(cmd, "OFF") == 0) {
        DiagAcq_SetEnabled(false);
    } else if (strncmp(cmd, "SLOW ", 5U) == 0 && ParseNumber(cmd + 5, DIAG_MAX_SLOW_MS, &value)) {
        diagTrace.slowMs = value;
    } else if (strcmp(cmd, "SPIN") == 0) {
        if (!DiagAcq_StartSpin()) {
            QueueReply("ERR DIAG SPIN only in polling variant", "");
            return true;
        }
    } else if (strcmp(cmd, "BURST") == 0) {
        /* Only steps burstRequests; DiagProc starts (or restarts) the burst. */
        if (!DiagAcq_RequestBurst()) {
            QueueReply("ERR DIAG BURST only in pipeline", "");
            return true;
        }
    } else if (strncmp(cmd, "PAUSE ", 6U) == 0 && ParseNumber(cmd + 6, DIAG_MAX_PAUSE_MS, &value)) {
        if (!Telemetry_RequestPause(value)) {
            QueueReply("ERR DIAG PAUSE only in pipeline", "");
            return true;
        }
    } else {
        QueueReply("ERR DIAG ", cmd);
        return true;
    }
    QueueReply("ACK DIAG ", cmd);
    return true;
}
