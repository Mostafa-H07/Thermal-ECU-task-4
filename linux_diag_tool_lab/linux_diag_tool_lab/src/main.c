/* Lab 5 Linux tool, Task 4 version: one program owns the serial port and
 * does four jobs.
 *
 *  1. Keeps the Lab 4 thermal input alive: sends "SENSOR A B" every 100 ms.
 *  2. Sends DIAG commands: typed on the keyboard, or by a scripted test.
 *  3. Reads the D lines (D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs>), checks
 *     the sequence numbers and ages on the laptop (missing, repeated, stale)
 *     and logs every field to a CSV file with a laptop timestamp.
 *  4. Reads the S status line (once per second) and shows the board counters.
 *
 * The board counters are totals since reset, so the tests compare DELTAS
 * between the first and the last S line of the run.
 *
 * Display: a live ncurses dashboard (panel on top, scrolling event log, command
 * box at the bottom), built like the Task 3 thermal terminal: one poll() loop,
 * non-blocking serial and keyboard, no threads. --plain gives the old
 * line-by-line output; it is also used when stdin/stdout is not a terminal.
 * After a scripted test the tool leaves ncurses and prints the full summary
 * on normal stdout, ready to copy into the report.
 *
 * Usage:
 *   diag_tool [--plain] DEVICE [normal|burst|pause|slow] [LOGFILE]
 *   diag_tool [--plain] --replay FILE [normal|burst|pause|slow] [LOGFILE]
 *
 *   no test name : interactive; type DIAG commands, /quit or Ctrl+C to stop.
 *   normal       : 60 s at NORMAL; no loss, age, high-water and rate checks.
 *   burst        : DIAG BURST after 3 s, runs until 5 s after the burst ends.
 *   pause        : DIAG PAUSE 1000 after 3 s, runs 5 s more.
 *   slow         : DIAG SLOW 20 for 5 s (a slow consumer), then DIAG SLOW 0.
 *   --replay     : reads board lines from a text file instead of the serial
 *                  port (no board needed). Time is simulated: each D line
 *                  advances it by one block (64 / rateHz s). The dashboard
 *                  replays at that pace; --plain reads the file at once.
 *                  Commands are shown but not sent. */
#include <errno.h>
#include <fcntl.h>
#include <ncurses.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifndef DIAG_LOG_DIR
#define DIAG_LOG_DIR "."
#endif

#define LINE_MAX_LENGTH 256
#define SAMPLES_PER_BLOCK 64
#define STALE_AGE_US 32000UL     /* R4: a record older than 32 ms is stale. */
#define FINAL_WAIT_S 2.0         /* After a test, wait for a final S line. */
#define MAX_PRINTED_EVENTS 30    /* Gap / repeat / stale lines printed per run (--plain). */
#define RING_SLOTS 16

static volatile sig_atomic_t stopRequested;

static void RequestStop(int signalNumber)
{
    (void)signalNumber;
    stopRequested = 1;
}

static double NowSeconds(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

static int OpenSerial(const char *device)
{
    const int fd = open(device, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    if (fd < 0) {
        return -1;
    }
    struct termios settings;
    if (tcgetattr(fd, &settings) == 0) {
        cfmakeraw(&settings);
        settings.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
        settings.c_cflag |= CS8 | CLOCAL | CREAD;
        settings.c_iflag &= ~(IXON | IXOFF | IXANY);
        if (cfsetispeed(&settings, B115200) == 0
            && cfsetospeed(&settings, B115200) == 0
            && tcsetattr(fd, TCSANOW, &settings) == 0) {
            tcflush(fd, TCIOFLUSH);
            return fd;
        }
    }
    const int error = errno;
    close(fd);
    errno = error;
    return -1;
}

/* ---- Scripted tests --------------------------------------------------- */
typedef struct {
    double at;                  /* Seconds after the start of the run. */
    const char *command;
} TimedCommand;

typedef struct {
    const char *name;
    double duration;            /* Then FINAL_WAIT_S more for a final S line. */
    int commandCount;
    TimedCommand commands[2];
    int lossKeyCount;           /* 0: the normal checks instead. */
    const char *lossKeys[3];    /* Laptop missing must equal the sum of these deltas. */
} Test;

static const Test tests[] = {
    /* 2 s to settle, then 60 s at NORMAL. */
    { "normal", 62.0, 0, { { 0.0, NULL } }, 0, { NULL } },
    /* Wait 3 s, BURST for 10 s, then 5 s more. */
    { "burst", 18.0, 1, { { 3.0, "DIAG BURST" } }, 3, { "ovf", "disc", "skip" } },
    /* Wait 3 s, PAUSE 1000, then 5 s more. */
    { "pause", 8.0, 1, { { 3.0, "DIAG PAUSE 1000" } }, 1, { "ovf" } },
    /* 2 s to settle, SLOW 20 for 5 s, then 3 s more. */
    { "slow", 10.0, 2, { { 2.0, "DIAG SLOW 20" }, { 7.0, "DIAG SLOW 0" } },
      3, { "ovf", "disc", "skip" } },
};

/* ---- Output: plain stdout, or the dashboard's event log ----------------- */
/* How a line is shown in the dashboard. Plain output has no colours. */
typedef enum {
    STYLE_NOTE,     /* default colour */
    STYLE_OK,       /* green: ACK, PASS, all good */
    STYLE_WARN,     /* yellow: ERR replies, broken lines, stale records */
    STYLE_LOSS,     /* red: gaps, repeats, loss counters moving, FAIL */
    STYLE_TX,       /* cyan: commands sent */
    STYLE_DIM       /* dim: hints */
} Style;

enum { PAIR_GREEN = 1, PAIR_YELLOW, PAIR_RED, PAIR_CYAN };

#define LOG_LINES 500
#define LOG_WIDTH 256
#define INPUT_SIZE 64
#define RECALL_SIZE 50
#define DASHBOARD_ROWS 6

typedef struct {
    char text[LOG_WIDTH];
    Style style;
} LogLine;

typedef struct {
    bool on;                    /* ncurses is active. */
    bool colors;
    bool replay;
    const char *source;         /* Serial device or replay file. */
    const Test *test;
    int nextCommand;            /* Next timed command of the test. */
    bool finished, passed;      /* Test over, and its result. */
    double now;                 /* Run time (simulated in replay). */
    double lastRecordReal;      /* NowSeconds() of the last D line; < 0: none yet. */
    unsigned long recordsLastSecond;
    unsigned long lastAgeUs;
    char lastRecordLine[LINE_MAX_LENGTH];
    bool verbose;
    bool quit;
    bool replayDone;

    LogLine log[LOG_LINES];
    size_t logStart, logCount, scrollBack;
    char partial[LOG_WIDTH];    /* Output text not yet ended by '\n'. */
    size_t partialLength;
    Style partialStyle;

    char input[INPUT_SIZE];
    size_t inputLength, cursor;
    char recall[RECALL_SIZE][INPUT_SIZE];
    size_t recallCount;
    long recallPos;             /* -1: editing a new line. */
    char draft[INPUT_SIZE];
} Display;

static Display ui = { .lastRecordReal = -1.0, .recallPos = -1 };

/* Bounded string copy that tolerates source and destination in one object. */
static void CopyText(char *destination, size_t size, const char *source)
{
    size_t length = strlen(source);
    if (length >= size) {
        length = size - 1U;
    }
    memmove(destination, source, length);
    destination[length] = '\0';
}

static void LogAppend(Style style, const char *text)
{
    size_t index;
    if (ui.logCount < LOG_LINES) {
        index = (ui.logStart + ui.logCount++) % LOG_LINES;
    } else {
        index = ui.logStart;
        ui.logStart = (ui.logStart + 1U) % LOG_LINES;
    }
    LogLine *line = &ui.log[index];
    line->style = style;
    snprintf(line->text, sizeof line->text, "%8.3f s  %s", ui.now, text);
    /* New lines do not pull the user out of the history being read. */
    if (ui.scrollBack > 0U && ui.scrollBack + 1U < ui.logCount) {
        ++ui.scrollBack;
    }
}

/* printf() in --plain mode; in the dashboard, each finished line goes to the
 * event log, coloured by the first non-NOTE style given for it. */
__attribute__((format(printf, 2, 3)))
static void Out(Style style, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    if (!ui.on) {
        vprintf(format, args);
        va_end(args);
        return;
    }
    char text[2 * LOG_WIDTH];
    vsnprintf(text, sizeof text, format, args);
    va_end(args);
    for (const char *p = text; *p != '\0'; ++p) {
        if (style != STYLE_NOTE && ui.partialStyle == STYLE_NOTE) {
            ui.partialStyle = style;
        }
        if (*p == '\n') {
            ui.partial[ui.partialLength] = '\0';
            LogAppend(ui.partialStyle, ui.partial);
            ui.partialLength = 0U;
            ui.partialStyle = STYLE_NOTE;
        } else if (ui.partialLength + 1U < sizeof ui.partial) {
            ui.partial[ui.partialLength++] = *p;
        }
    }
}

/* fd < 0 means replay mode: the command is only shown. */
static void SendLine(int fd, const char *text, bool echo)
{
    if (fd < 0) {
        if (echo) {
            Out(STYLE_TX, "TX (replay, not sent) %s\n", text);
        }
        return;
    }
    char frame[LINE_MAX_LENGTH];
    const int length = snprintf(frame, sizeof frame, "%s\r\n", text);
    if (length <= 0 || (size_t)length >= sizeof frame) {
        return;
    }
    size_t done = 0;
    while (done < (size_t)length) {
        const ssize_t n = write(fd, frame + done, (size_t)length - done);
        if (n > 0) {
            done += (size_t)n;
        } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
            Out(STYLE_LOSS, "serial write: %s\n", strerror(errno));
            return;
        }
    }
    if (echo) {
        Out(STYLE_TX, "TX %s\n", text);
    }
}

/* ---- The S status line ------------------------------------------------- */
/* Parsed generically: "S <variant> key=value key=value ... gapmax=N". Every
 * value is kept as text; values that are whole numbers are also kept as
 * numbers (clk=HSE is text only). */
#define STATUS_MAX_FIELDS 32

typedef struct {
    char key[16];
    char text[24];
    long long value;
    bool numeric;
} StatusField;

typedef struct {
    char variant[24];
    int count;
    StatusField fields[STATUS_MAX_FIELDS];
} StatusLine;

static bool ParseStatusLine(const char *line, StatusLine *out)
{
    char copy[LINE_MAX_LENGTH];
    snprintf(copy, sizeof copy, "%s", line);
    StatusLine s;
    memset(&s, 0, sizeof s);

    char *save = NULL;
    char *token = strtok_r(copy, " ", &save);
    if (token == NULL || strcmp(token, "S") != 0) {
        return false;
    }
    token = strtok_r(NULL, " ", &save);
    if (token == NULL || strchr(token, '=') != NULL || strlen(token) >= sizeof s.variant) {
        return false;
    }
    strcpy(s.variant, token);
    while ((token = strtok_r(NULL, " ", &save)) != NULL) {
        char *equals = strchr(token, '=');
        if (equals == NULL || equals == token || s.count == STATUS_MAX_FIELDS) {
            return false;
        }
        *equals = '\0';
        const char *value = equals + 1;
        StatusField *field = &s.fields[s.count];
        if (strlen(token) >= sizeof field->key || strlen(value) >= sizeof field->text) {
            return false;
        }
        strcpy(field->key, token);
        strcpy(field->text, value);
        char *end = NULL;
        errno = 0;
        field->value = strtoll(value, &end, 10);
        field->numeric = value[0] != '\0' && *end == '\0' && errno == 0;
        ++s.count;
    }
    /* The format ends with gapmax: a line without it was cut short. */
    if (s.count == 0 || strcmp(s.fields[s.count - 1].key, "gapmax") != 0) {
        return false;
    }
    *out = s;
    return true;
}

static bool StatusValue(const StatusLine *s, const char *key, long long *value)
{
    for (int i = 0; i < s->count; ++i) {
        if (strcmp(s->fields[i].key, key) == 0) {
            if (!s->fields[i].numeric) {
                return false;
            }
            *value = s->fields[i].value;
            return true;
        }
    }
    return false;
}

static const char *StatusText(const StatusLine *s, const char *key)
{
    for (int i = 0; i < s->count; ++i) {
        if (strcmp(s->fields[i].key, key) == 0) {
            return s->fields[i].text;
        }
    }
    return "--";
}

/* ---- What we saw from the board -------------------------------------- */
typedef struct {
    /* D records, timed by the laptop clock. */
    unsigned long records;
    unsigned long recordsThisSecond;
    unsigned long peakRecordsPerSecond;
    unsigned long long dLineBytes;      /* Including the \r\n. */
    double firstRecordTime, lastRecordTime;
    unsigned long ratedRecords;         /* Records after the first second. */
    double ratedFirstTime, ratedLastTime;
    unsigned long seq, minValue, maxValue, avgValue, rateHz, maxRateHz;

    /* Laptop-side checks, counted from the first seq received. */
    bool haveSeq;
    unsigned long lastSeq;
    unsigned long missing, repeated, staleRecords, maxAgeUs;
    unsigned long *ages;
    size_t ageCount, ageCapacity;
    unsigned long eventsPrinted;

    /* S lines: the first and the latest of the run. */
    unsigned long statusLines;
    StatusLine firstStatus, lastStatus;
    bool haveHw;
    long long maxHw;

    /* Other lines. */
    unsigned long acks, errs, brokenLines;
} Evidence;

static Evidence ev;
static FILE *logFile;

typedef enum { LINE_RECORD, LINE_STATUS, LINE_REPLY, LINE_BROKEN } LineKind;

__attribute__((format(printf, 3, 4)))
static void NoteEvent(Style style, double t, const char *format, ...)
{
    char body[LOG_WIDTH];
    va_list args;
    va_start(args, format);
    vsnprintf(body, sizeof body, format, args);
    va_end(args);
    if (ui.on) {
        Out(style, "%s\n", body);   /* The event log is bounded by itself. */
        return;
    }
    ++ev.eventsPrinted;
    if (ev.eventsPrinted > MAX_PRINTED_EVENTS) {
        if (ev.eventsPrinted == MAX_PRINTED_EVENTS + 1) {
            printf("   ! (more gaps / repeats / stale records: not printed, see the totals)\n");
        }
        return;
    }
    printf("   ! %8.3f s  %s\n", t, body);
}

static void KeepAge(unsigned long ageUs)
{
    if (ev.ageCount == ev.ageCapacity) {
        const size_t capacity = ev.ageCapacity == 0 ? 4096 : ev.ageCapacity * 2;
        unsigned long *grown = realloc(ev.ages, capacity * sizeof *grown);
        if (grown == NULL) {
            return;     /* Out of memory: the median uses the ages kept so far. */
        }
        ev.ages = grown;
        ev.ageCapacity = capacity;
    }
    ev.ages[ev.ageCount++] = ageUs;
}

static void HandleRecord(unsigned long seq, unsigned long ageUs, double t)
{
    /* Sequence check (R4 on the laptop). A number equal to or lower than the
     * last one is repeated or reordered; the last seq is not moved back. */
    if (!ev.haveSeq) {
        ev.haveSeq = true;
        ev.lastSeq = seq;
    } else if (seq <= ev.lastSeq) {
        ++ev.repeated;
        NoteEvent(STYLE_LOSS, t, "repeated/reordered: seq %lu after %lu", seq, ev.lastSeq);
    } else {
        if (seq > ev.lastSeq + 1) {
            const unsigned long gap = seq - ev.lastSeq - 1;
            ev.missing += gap;
            NoteEvent(STYLE_LOSS, t, "gap: seq %lu after %lu, %lu missing", seq, ev.lastSeq, gap);
        }
        ev.lastSeq = seq;
    }

    if (ageUs > ev.maxAgeUs) {
        ev.maxAgeUs = ageUs;
    }
    if (ageUs > STALE_AGE_US) {
        ++ev.staleRecords;
        NoteEvent(STYLE_WARN, t, "stale: seq %lu age %lu us > %lu us", seq, ageUs, STALE_AGE_US);
    }
    KeepAge(ageUs);
}

static void PrintStatus(const StatusLine *s)
{
    printf("   board %s:", s->variant);
    for (int i = 0; i < s->count; ++i) {
        printf(" %s=%s", s->fields[i].key, s->fields[i].text);
    }
    printf("\n");
}

/* --plain prints every S line; the dashboard shows it in the panel and logs
 * only what changed. previous is NULL for the first S line of the run. */
static void ShowStatus(const StatusLine *previous, const StatusLine *s)
{
    if (!ui.on) {
        PrintStatus(s);
        return;
    }
    static const char *const watched[] = { "ovf", "disc", "skip", "dmaovr", "own" };
    if (previous == NULL) {
        Out(STYLE_OK, "first S line: %s clk=%s\n", s->variant, StatusText(s, "clk"));
        for (size_t i = 0; i < sizeof watched / sizeof watched[0]; ++i) {
            long long value;
            if (StatusValue(s, watched[i], &value) && value != 0) {
                Out(STYLE_WARN, "board %s is already %lld: reset the board before a test "
                    "(the tests use deltas)\n", watched[i], value);
            }
        }
        return;
    }
    if (strcmp(previous->variant, s->variant) != 0
        || strcmp(StatusText(previous, "clk"), StatusText(s, "clk")) != 0) {
        Out(STYLE_WARN, "board now %s clk=%s (was %s clk=%s)\n", s->variant,
            StatusText(s, "clk"), previous->variant, StatusText(previous, "clk"));
    }
    for (size_t i = 0; i < sizeof watched / sizeof watched[0]; ++i) {
        long long before, after;
        if (StatusValue(previous, watched[i], &before) && StatusValue(s, watched[i], &after)
            && before != after) {
            Out(STYLE_LOSS, "board %s %lld -> %lld (%+lld)\n", watched[i], before, after,
                after - before);
        }
    }
}

static LineKind HandleBoardLine(const char *line, double t, bool verbose)
{
    unsigned long seq, mn, mx, avg, rate, ageUs;
    char extra;
    if (sscanf(line, "D,%lu,%lu,%lu,%lu,%lu,%lu%c",
               &seq, &mn, &mx, &avg, &rate, &ageUs, &extra) == 6) {
        ++ev.records;
        ++ev.recordsThisSecond;
        ev.dLineBytes += strlen(line) + 2;      /* + "\r\n" */
        if (ev.records == 1) {
            ev.firstRecordTime = t;
        }
        ev.lastRecordTime = t;
        /* The rate check skips the first second. */
        if (t >= ev.firstRecordTime + 1.0) {
            if (ev.ratedRecords == 0) {
                ev.ratedFirstTime = t;
            }
            ++ev.ratedRecords;
            ev.ratedLastTime = t;
        }
        ev.seq = seq;
        ev.minValue = mn;
        ev.maxValue = mx;
        ev.avgValue = avg;
        ev.rateHz = rate;
        if (rate > ev.maxRateHz) {
            ev.maxRateHz = rate;
        }
        fprintf(logFile, "%.3f,%lu,%lu,%lu,%lu,%lu,%lu\n", t, seq, mn, mx, avg, rate, ageUs);
        if (verbose) {
            printf("RX %s\n", line);
        }
        /* For the dashboard panel. */
        ui.lastRecordReal = NowSeconds();
        ui.lastAgeUs = ageUs;
        CopyText(ui.lastRecordLine, sizeof ui.lastRecordLine, line);
        HandleRecord(seq, ageUs, t);
        return LINE_RECORD;
    }
    if (line[0] == 'S' && line[1] == ' ') {
        StatusLine status;
        if (ParseStatusLine(line, &status)) {
            const StatusLine previous = ev.lastStatus;
            ++ev.statusLines;
            if (ev.statusLines == 1) {
                ev.firstStatus = status;
            }
            ev.lastStatus = status;
            long long hw;
            if (StatusValue(&status, "hw", &hw) && (!ev.haveHw || hw > ev.maxHw)) {
                ev.haveHw = true;
                ev.maxHw = hw;
            }
            ShowStatus(ev.statusLines > 1 ? &previous : NULL, &status);
            return LINE_STATUS;
        }
    }
    if (strncmp(line, "ACK", 3) == 0 || strncmp(line, "ERR", 3) == 0) {
        if (strncmp(line, "ACK DIAG", 8) == 0) {
            ++ev.acks;
        } else if (strncmp(line, "ERR DIAG", 8) == 0) {
            ++ev.errs;
        }
        Out(line[0] == 'A' ? STYLE_OK : STYLE_WARN, "RX %s\n", line);
        return LINE_REPLY;
    }
    /* Anything else arrived cut or garbled (USB/WSL), or is not from this firmware. */
    ++ev.brokenLines;
    Out(STYLE_WARN, "RX (broken line) %s\n", line);
    return LINE_BROKEN;
}

static void PrintSecondSummary(double t)
{
    if (ev.recordsThisSecond > ev.peakRecordsPerSecond) {
        ev.peakRecordsPerSecond = ev.recordsThisSecond;
    }
    ui.recordsLastSecond = ev.recordsThisSecond;
    if (!ui.on) {
        /* Expected: rate / 64 blocks per second (62.5 at 4000 Hz). */
        printf("%5.0f s  %lu rec/s (expected %.1f)  seq %lu  min %lu max %lu avg %lu  rate %lu Hz | "
               "laptop: missing %lu repeated %lu max age %lu us stale %lu broken %lu\n",
               t, ev.recordsThisSecond, (double)ev.rateHz / SAMPLES_PER_BLOCK, ev.seq,
               ev.minValue, ev.maxValue, ev.avgValue, ev.rateHz,
               ev.missing, ev.repeated, ev.maxAgeUs, ev.staleRecords, ev.brokenLines);
        fflush(stdout);
    }
    ev.recordsThisSecond = 0;
    fflush(logFile);
}

/* ---- Results ------------------------------------------------------------ */
/* Board counter change between the first and the last S line of the run. */
static bool StatusDelta(const char *key, long long *delta)
{
    long long first, last;
    if (ev.statusLines == 0 || !StatusValue(&ev.firstStatus, key, &first)
        || !StatusValue(&ev.lastStatus, key, &last)) {
        return false;
    }
    *delta = last - first;
    return true;
}

static void PrintDelta(const char *key)
{
    long long delta;
    if (StatusDelta(key, &delta)) {
        Out(delta != 0 ? STYLE_LOSS : STYLE_NOTE, " %s %+lld", key, delta);
    } else {
        Out(STYLE_NOTE, " %s n/a", key);
    }
}

static int CompareAges(const void *a, const void *b)
{
    const unsigned long x = *(const unsigned long *)a;
    const unsigned long y = *(const unsigned long *)b;
    return (x > y) - (x < y);
}

static double MedianAge(void)
{
    if (ev.ageCount == 0) {
        return 0.0;
    }
    qsort(ev.ages, ev.ageCount, sizeof ev.ages[0], CompareAges);
    const size_t middle = ev.ageCount / 2;
    if (ev.ageCount % 2 == 1) {
        return (double)ev.ages[middle];
    }
    return ((double)ev.ages[middle - 1] + (double)ev.ages[middle]) / 2.0;
}

static double RecordsPerSecond(void)
{
    const double span = ev.lastRecordTime - ev.firstRecordTime;
    return ev.records > 1 && span > 0.0 ? (double)(ev.records - 1) / span : 0.0;
}

static double AverageLineBytes(void)
{
    return ev.records > 0 ? (double)ev.dLineBytes / (double)ev.records : 0.0;
}

/* Everything the report's measurements table needs. */
static void PrintMeasurements(void)
{
    const double perSecond = RecordsPerSecond();
    const double lineBytes = AverageLineBytes();
    long long value, gapMin, gapMax;

    Out(STYLE_NOTE, "--- measurements (for the report table) ---\n");
    Out(STYLE_NOTE, "throughput  (laptop) %.1f rec/s average over %.1f s, peak %lu rec/s in one second\n",
        perSecond, ev.lastRecordTime - ev.firstRecordTime, ev.peakRecordsPerSecond);
    Out(STYLE_NOTE, "                     %.0f B/s average, peak %.0f B/s (D line %.1f B incl. \\r\\n)\n",
        perSecond * lineBytes, (double)ev.peakRecordsPerSecond * lineBytes, lineBytes);
    if (ev.haveHw && StatusValue(&ev.lastStatus, "hw", &value)) {
        Out(STYLE_NOTE, "backlog hw  (board)  largest %lld during the run, %lld at the end (of 16)\n",
            ev.maxHw, value);
    } else {
        Out(STYLE_NOTE, "backlog hw  (board)  n/a (no hw in the S lines)\n");
    }
    Out(STYLE_NOTE, "age         (laptop) max %lu us, median %.0f us over %zu records, %lu above %lu us\n",
        ev.maxAgeUs, MedianAge(), ev.ageCount, ev.staleRecords, STALE_AGE_US);
    if (ev.statusLines > 0 && StatusValue(&ev.lastStatus, "age", &value)) {
        Out(STYLE_NOTE, "age         (board)  max %lld us (S line age=)\n", value);
    }
    if (ev.statusLines > 0 && StatusValue(&ev.lastStatus, "gapmin", &gapMin)
        && StatusValue(&ev.lastStatus, "gapmax", &gapMax)) {
        Out(STYLE_NOTE, "jitter      (board)  gapmax - gapmin = %lld - %lld = %lld us (last S line)\n",
            gapMax, gapMin, gapMax - gapMin);
    } else {
        Out(STYLE_NOTE, "jitter      (board)  n/a (no gapmin/gapmax in the S lines)\n");
    }
    Out(STYLE_NOTE, "losses      (board)  deltas over %lu S lines:", ev.statusLines);
    PrintDelta("ovf");
    PrintDelta("miss");
    PrintDelta("disc");
    PrintDelta("skip");
    Out(STYLE_NOTE, "  (also");
    PrintDelta("dmaovr");
    PrintDelta("dup");
    PrintDelta("own");
    Out(STYLE_NOTE, ")\n");
    Out(STYLE_NOTE, "losses      (laptop) missing %lu, repeated %lu, broken lines %lu\n",
        ev.missing, ev.repeated, ev.brokenLines);
}

__attribute__((format(printf, 2, 3)))
static bool Check(bool ok, const char *format, ...)
{
    char text[LOG_WIDTH];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);
    va_end(args);
    Out(ok ? STYLE_OK : STYLE_LOSS, "  [%s] %s\n", ok ? "PASS" : "FAIL", text);
    return ok;
}

static bool Verdict(const Test *test, bool replay)
{
    Out(STYLE_NOTE, "\n===== %s test result =====\n", test->name);
    PrintMeasurements();
    Out(STYLE_NOTE, "--- checks (the limits are guidelines: see the measured values) ---\n");

    bool pass = Check(ev.records > 0 && ev.statusLines >= 2,
                      "data received: %lu D records, %lu S lines (need >= 1 and >= 2)",
                      ev.records, ev.statusLines);

    if (test->lossKeyCount == 0) {
        long long hw = ev.maxHw;
        const double span = ev.ratedLastTime - ev.ratedFirstTime;
        const double measured = ev.ratedRecords > 1 && span > 0.0
            ? (double)(ev.ratedRecords - 1) / span * SAMPLES_PER_BLOCK : 0.0;
        pass &= Check(ev.missing == 0, "no missing records (laptop: %lu)", ev.missing);
        pass &= Check(ev.repeated == 0, "no repeated records (laptop: %lu)", ev.repeated);
        pass &= Check(ev.maxAgeUs < STALE_AGE_US, "max age %lu us < %lu us (%lu stale)",
                      ev.maxAgeUs, STALE_AGE_US, ev.staleRecords);
        if (ev.haveHw) {
            pass &= Check(hw < 12, "high-water %lld < 12", hw);
        } else {
            pass &= Check(false, "high-water < 12: no hw in the S lines");
        }
        pass &= Check(measured >= 3900.0 && measured <= 4100.0,
                      "measured rate %.0f Hz in 3900..4100 (%.2f rec/s x 64 over %.1f s, "
                      "first second skipped, laptop clock)",
                      measured, measured / SAMPLES_PER_BLOCK, span);
    } else {
        long long expected = 0;
        bool haveAll = true;
        char detail[128] = "";
        size_t used = 0;
        for (int i = 0; i < test->lossKeyCount; ++i) {
            long long delta = 0;
            if (!StatusDelta(test->lossKeys[i], &delta)) {
                haveAll = false;
            }
            expected += delta;
            const int n = snprintf(detail + used, sizeof detail - used, "%s%s %+lld",
                                   i == 0 ? "" : " + ", test->lossKeys[i], delta);
            if (n > 0 && (size_t)n < sizeof detail - used) {
                used += (size_t)n;
            }
        }
        if (haveAll) {
            pass &= Check((long long)ev.missing == expected,
                          "laptop missing %lu == board %s = %lld",
                          ev.missing, detail, expected);
        } else {
            pass &= Check(false, "laptop missing %lu: board counters not all in the S lines (%s)",
                          ev.missing, detail);
        }
        long long boardMiss;
        if (StatusDelta("miss", &boardMiss)) {
            Out(STYLE_NOTE, "  info: board Telemetry saw miss %+lld, laptop saw %lu missing, "
                "%lu repeated\n", boardMiss, ev.missing, ev.repeated);
        }
        if (strcmp(test->name, "burst") == 0) {
            Out(STYLE_NOTE, "  info: highest rateHz in the D lines %lu (8000 during BURST)\n",
                ev.maxRateHz);
        }
    }

    if (!replay && test->commandCount > 0
        && (ev.acks < (unsigned long)test->commandCount || ev.errs > 0)) {
        Out(STYLE_WARN, "  WARNING: sent %d DIAG command(s), got %lu ACK DIAG and %lu ERR DIAG: "
            "the test may not have run as planned.\n", test->commandCount, ev.acks, ev.errs);
    }
    Out(pass ? STYLE_OK : STYLE_LOSS, "RESULT %s: %s\n", test->name, pass ? "PASS" : "FAIL");
    Out(STYLE_NOTE, "Reset the board before each test: its counters are totals since reset.\n");
    return pass;
}

/* ---- Dashboard (ncurses) ------------------------------------------------ */
/* Writes left to right on one row, clipping at the right edge. */
typedef struct {
    int row;
    int column;
    int limit;
} Pen;

__attribute__((format(printf, 4, 5)))
static void PenPut(Pen *pen, int pair, attr_t attributes, const char *format, ...)
{
    char text[LOG_WIDTH];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof text, format, args);
    va_end(args);
    if (pen->column >= pen->limit) {
        return;
    }
    if (!ui.colors && pair == PAIR_RED) {
        attributes |= A_BOLD;
    }
    const attr_t style = attributes | (ui.colors && pair != 0 ? COLOR_PAIR(pair) : 0);
    attron(style);
    mvaddnstr(pen->row, pen->column, text, pen->limit - pen->column);
    attroff(style);
    pen->column += (int)strlen(text);
}

static int StylePair(Style style, attr_t *attributes)
{
    *attributes = A_NORMAL;
    switch (style) {
    case STYLE_OK:
        return PAIR_GREEN;
    case STYLE_WARN:
        return PAIR_YELLOW;
    case STYLE_LOSS:
        *attributes = A_BOLD;
        return PAIR_RED;
    case STYLE_TX:
        return PAIR_CYAN;
    case STYLE_DIM:
        *attributes = A_DIM;
        return 0;
    case STYLE_NOTE:
    default:
        return 0;
    }
}

/* Ring level: green below the normal-test limit (12), yellow up to full, red when full. */
static int LevelPair(long long level)
{
    return level < 12 ? PAIR_GREEN : level < RING_SLOTS ? PAIR_YELLOW : PAIR_RED;
}

/* A board counter: total since reset, and the change during this run when it differs. */
static void PenBoardCounter(Pen *pen, const char *key)
{
    long long total, delta = 0;
    if (ev.statusLines == 0 || !StatusValue(&ev.lastStatus, key, &total)) {
        PenPut(pen, 0, A_DIM, " %s --", key);
        return;
    }
    StatusDelta(key, &delta);
    const int pair = delta != 0 ? PAIR_RED : total != 0 ? PAIR_YELLOW : PAIR_GREEN;
    PenPut(pen, 0, A_NORMAL, " %s ", key);
    PenPut(pen, pair, A_BOLD, "%lld", total);
    if (delta != total) {
        PenPut(pen, pair, A_NORMAL, "(%+lld)", delta);
    }
}

static void PenLaptopCounter(Pen *pen, const char *name, unsigned long value, int badPair)
{
    PenPut(pen, 0, A_NORMAL, " %s ", name);
    PenPut(pen, value != 0 ? badPair : PAIR_GREEN, A_BOLD, "%lu", value);
}

static void PenStatusValue(Pen *pen, const char *label, const char *key)
{
    const char *text = ev.statusLines > 0 ? StatusText(&ev.lastStatus, key) : "--";
    PenPut(pen, 0, A_NORMAL, "%s", label);
    PenPut(pen, 0, A_BOLD, "%s", text);
}

static void DrawPanel(int columns, double realNow)
{
    const StatusLine *s = &ev.lastStatus;
    const bool haveStatus = ev.statusLines > 0;
    long long value;

    /* Row 0: link, data, firmware, rate, test countdown. */
    Pen pen = { 0, 0, columns - 1 };
    PenPut(&pen, 0, A_BOLD, "diag_tool");
    if (ui.replay) {
        PenPut(&pen, 0, A_NORMAL, " | replay %s | simulated %.1f s | ", ui.source, ui.now);
    } else {
        PenPut(&pen, 0, A_NORMAL, " | %s | 115200 8N1 | ", ui.source);
    }
    if (ui.finished) {
        PenPut(&pen, 0, A_DIM, "DONE");     /* The tool no longer reads the port. */
    } else if (ui.lastRecordReal >= 0.0 && realNow - ui.lastRecordReal <= 1.0) {
        PenPut(&pen, PAIR_GREEN, A_BOLD, "LIVE");
    } else {
        PenPut(&pen, PAIR_RED, A_BOLD | A_REVERSE, " NO DATA ");
    }
    if (ui.scrollBack > 0U) {
        PenPut(&pen, PAIR_YELLOW, A_BOLD, " HISTORY");
    }
    if (haveStatus) {
        PenPut(&pen, 0, A_NORMAL, " | %s clk=%s", s->variant, StatusText(s, "clk"));
    } else {
        PenPut(&pen, 0, A_DIM, " | no S line yet");
    }
    PenPut(&pen, 0, A_NORMAL, " | %lu D lines/s", ui.recordsLastSecond);
    if (ui.test != NULL) {
        const Test *test = ui.test;
        PenPut(&pen, 0, A_NORMAL, " | ");
        if (ui.finished) {
            PenPut(&pen, ui.passed ? PAIR_GREEN : PAIR_RED, A_BOLD | A_REVERSE,
                   " TEST %s %s ", test->name, ui.passed ? "PASS" : "FAIL");
        } else if (ui.now < test->duration) {
            PenPut(&pen, PAIR_CYAN, A_BOLD, "TEST %s %.0f/%.0f s, %.0f s left", test->name,
                   ui.now, test->duration, test->duration - ui.now);
            if (ui.nextCommand < test->commandCount) {
                const TimedCommand *next = &test->commands[ui.nextCommand];
                PenPut(&pen, PAIR_CYAN, A_NORMAL, " | %s in %.0f s", next->command,
                       next->at - ui.now);
            }
        } else {
            PenPut(&pen, PAIR_CYAN, A_BOLD, "TEST %s: final S line, %.0f s",
                   test->name, test->duration + FINAL_WAIT_S - ui.now);
        }
    }

    /* Row 1: ring occupancy and high-water mark. */
    pen = (Pen){ 1, 0, columns - 1 };
    PenPut(&pen, 0, A_BOLD, "Ring   ");
    if (haveStatus && StatusValue(s, "occ", &value)) {
        char bar[RING_SLOTS + 1];
        for (int i = 0; i < RING_SLOTS; ++i) {
            bar[i] = i < value ? '#' : '.';
        }
        bar[RING_SLOTS] = '\0';
        PenPut(&pen, 0, A_NORMAL, " occ ");
        PenPut(&pen, LevelPair(value), A_BOLD, "%2lld", value);
        PenPut(&pen, 0, A_NORMAL, "/%d [", RING_SLOTS);
        PenPut(&pen, LevelPair(value), A_BOLD, "%s", bar);
        PenPut(&pen, 0, A_NORMAL, "]");
    } else {
        PenPut(&pen, 0, A_DIM, " occ --/%d [................]", RING_SLOTS);
    }
    if (haveStatus && StatusValue(s, "hw", &value)) {
        PenPut(&pen, 0, A_NORMAL, "  hw ");
        PenPut(&pen, LevelPair(value), A_BOLD, "%lld", value);
        PenPut(&pen, 0, A_NORMAL, "/%d", RING_SLOTS);
    } else {
        PenPut(&pen, 0, A_DIM, "  hw --");
    }
    PenStatusValue(&pen, "   prod ", "prod");
    PenStatusValue(&pen, "  cons ", "cons");

    /* Row 2: stream rates, sequence and age. */
    pen = (Pen){ 2, 0, columns - 1 };
    PenPut(&pen, 0, A_BOLD, "Stream ");
    PenStatusValue(&pen, " rate ", "rate");
    PenPut(&pen, 0, A_NORMAL, " Hz");
    PenStatusValue(&pen, "  meas ", "meas");
    PenPut(&pen, 0, A_DIM, " (board)");
    PenPut(&pen, 0, A_NORMAL, " | ");
    PenPut(&pen, 0, A_BOLD, "%.1f", RecordsPerSecond());
    PenPut(&pen, 0, A_NORMAL, " rec/s ");
    PenPut(&pen, 0, A_BOLD, "%.0f", RecordsPerSecond() * AverageLineBytes());
    PenPut(&pen, 0, A_NORMAL, " B/s");
    PenPut(&pen, 0, A_DIM, " (laptop)");
    PenPut(&pen, 0, A_NORMAL, " | seq ");
    PenPut(&pen, 0, A_BOLD, "%lu", ev.seq);
    PenPut(&pen, 0, A_NORMAL, " | age ");
    PenPut(&pen, ui.lastAgeUs > STALE_AGE_US ? PAIR_YELLOW : 0, A_BOLD, "%lu", ui.lastAgeUs);
    PenPut(&pen, 0, A_NORMAL, " now / ");
    PenPut(&pen, ev.maxAgeUs > STALE_AGE_US ? PAIR_RED : PAIR_GREEN, A_BOLD, "%lu", ev.maxAgeUs);
    PenPut(&pen, 0, A_NORMAL, " max us");

    /* Row 3: losses, board and laptop side by side. */
    pen = (Pen){ 3, 0, columns - 1 };
    PenPut(&pen, 0, A_BOLD, "Losses ");
    PenPut(&pen, 0, A_DIM, " board:");
    PenBoardCounter(&pen, "ovf");
    PenBoardCounter(&pen, "dmaovr");
    PenBoardCounter(&pen, "disc");
    PenBoardCounter(&pen, "skip");
    PenBoardCounter(&pen, "own");
    PenPut(&pen, 0, A_NORMAL, " |");
    PenPut(&pen, 0, A_DIM, " laptop:");
    PenLaptopCounter(&pen, "miss", ev.missing, PAIR_RED);
    PenLaptopCounter(&pen, "dup", ev.repeated, PAIR_RED);
    PenLaptopCounter(&pen, "stale", ev.staleRecords, PAIR_YELLOW);
    PenPut(&pen, 0, A_NORMAL, " |");
    PenPut(&pen, 0, A_DIM, " board:");
    PenBoardCounter(&pen, "miss");
    PenBoardCounter(&pen, "dup");

    /* Row 4: timing from the S line (board, DWT cycle counter). */
    pen = (Pen){ 4, 0, columns - 1 };
    PenPut(&pen, 0, A_BOLD, "Timing ");
    PenStatusValue(&pen, " cb ", "cb");
    PenStatusValue(&pen, "  lat ", "lat");
    PenStatusValue(&pen, "  proc ", "proc");
    PenStatusValue(&pen, "  gapmin ", "gapmin");
    PenStatusValue(&pen, "  gapmax ", "gapmax");
    long long gapMin, gapMax;
    if (haveStatus && StatusValue(s, "gapmin", &gapMin) && StatusValue(s, "gapmax", &gapMax)) {
        PenPut(&pen, 0, A_NORMAL, "  jitter ");
        PenPut(&pen, 0, A_BOLD, "%lld", gapMax - gapMin);
    } else {
        PenPut(&pen, 0, A_DIM, "  jitter --");
    }
    PenPut(&pen, 0, A_NORMAL, " us");

    /* Row 5: the last D line, only in verbose mode. */
    pen = (Pen){ 5, 0, columns - 1 };
    PenPut(&pen, 0, A_BOLD, "Last D ");
    if (!ui.verbose) {
        PenPut(&pen, 0, A_DIM, " hidden (/v shows it)");
    } else if (ui.lastRecordLine[0] != '\0') {
        PenPut(&pen, PAIR_CYAN, A_NORMAL, " %s", ui.lastRecordLine);
    } else {
        PenPut(&pen, 0, A_DIM, " none yet");
    }
}

static void DrawScreen(void)
{
    int rows, columns;
    getmaxyx(stdscr, rows, columns);
    erase();
    if (rows < DASHBOARD_ROWS + 8 || columns < 60) {
        if (rows > 0 && columns > 1) {
            mvaddnstr(0, 0, "Resize the terminal to at least 60 x 14 (120+ columns recommended).",
                      columns - 1);
        }
        refresh();
        return;
    }
    DrawPanel(columns, NowSeconds());
    mvhline(DASHBOARD_ROWS, 0, ACS_HLINE, columns);

    const int logTop = DASHBOARD_ROWS + 1;
    const size_t visible = (size_t)(rows - 4 - logTop);
    const size_t end = ui.logCount - ui.scrollBack;
    const size_t first = end > visible ? end - visible : 0U;
    int row = logTop;
    for (size_t item = first; item < end; ++item) {
        const LogLine *line = &ui.log[(ui.logStart + item) % LOG_LINES];
        attr_t attributes;
        const int pair = StylePair(line->style, &attributes);
        if (!ui.colors && pair == PAIR_RED) {
            attributes |= A_BOLD;
        }
        const attr_t style = attributes | (ui.colors && pair != 0 ? COLOR_PAIR(pair) : 0);
        attron(style);
        mvaddnstr(row++, 1, line->text, columns - 2);
        attroff(style);
    }

    const int boxTop = rows - 4;
    mvhline(boxTop, 1, ACS_HLINE, columns - 2);
    mvaddch(boxTop, 0, ACS_ULCORNER);
    mvaddch(boxTop, columns - 1, ACS_URCORNER);
    mvaddnstr(boxTop, 2, " Command: Enter sends, Up/Down recall, PgUp/PgDn scroll the log, /quit exits ",
              columns - 4);
    mvaddch(boxTop + 1, 0, ACS_VLINE);
    mvaddch(boxTop + 1, columns - 1, ACS_VLINE);
    mvaddstr(boxTop + 1, 1, "> ");
    mvhline(boxTop + 2, 1, ACS_HLINE, columns - 2);
    mvaddch(boxTop + 2, 0, ACS_LLCORNER);
    mvaddch(boxTop + 2, columns - 1, ACS_LRCORNER);
    attron(A_DIM);
    mvaddnstr(rows - 1, 0,
              "DIAG BURST | DIAG PAUSE 1000 | DIAG SLOW 20 | DIAG SLOW 0 | DIAG OFF | DIAG ON"
              " | /v | /help | /quit", columns - 1);
    attroff(A_DIM);

    const size_t width = (size_t)(columns - 5);
    const size_t offset = ui.cursor >= width ? ui.cursor - width + 1U : 0U;
    mvaddnstr(boxTop + 1, 3, ui.input + offset, (int)width);
    move(boxTop + 1, 3 + (int)(ui.cursor - offset));
    refresh();
}

static void ShowHelp(void)
{
    static const char *const lines[] = {
        "Board commands (sent as typed + \\r\\n):",
        "  DIAG BURST          8 kHz for 10 s, then back to 4 kHz by itself",
        "  DIAG PAUSE <ms>     Telemetry stops reading the ring for <ms> (0..5000)",
        "  DIAG SLOW <ms>      slow consumer; DIAG SLOW 0 ends it",
        "  DIAG OFF | DIAG ON | DIAG SPIN (polling build)",
        "Local: /v shows the last D line in the panel, /clear, /help, /quit",
        "Keys: Up/Down recall, PgUp/PgDn scroll the log, End on empty input = live, Ctrl+U clears",
    };
    for (size_t i = 0; i < sizeof lines / sizeof lines[0]; ++i) {
        Out(STYLE_NOTE, "%s\n", lines[i]);
    }
}

static void RememberCommand(const char *text)
{
    if (ui.recallCount > 0U && strcmp(ui.recall[ui.recallCount - 1U], text) == 0) {
        return;
    }
    if (ui.recallCount == RECALL_SIZE) {
        memmove(ui.recall[0], ui.recall[1], (RECALL_SIZE - 1U) * INPUT_SIZE);
        --ui.recallCount;
    }
    CopyText(ui.recall[ui.recallCount++], INPUT_SIZE, text);
}

static void SetInput(const char *text)
{
    CopyText(ui.input, sizeof ui.input, text);
    ui.inputLength = ui.cursor = strlen(ui.input);
}

static void LocalCommand(void)
{
    if (strcmp(ui.input, "/quit") == 0) {
        ui.quit = true;
    } else if (strcmp(ui.input, "/v") == 0) {
        ui.verbose = !ui.verbose;
        Out(STYLE_NOTE, "verbose %s: the last D line is %s\n", ui.verbose ? "on" : "off",
            ui.verbose ? "shown in the panel" : "hidden");
    } else if (strcmp(ui.input, "/help") == 0) {
        ShowHelp();
    } else if (strcmp(ui.input, "/clear") == 0) {
        ui.logStart = ui.logCount = ui.scrollBack = 0U;
    } else {
        Out(STYLE_WARN, "unknown local command %s: type /help\n", ui.input);
    }
}

static void SubmitInput(int fd)
{
    if (ui.inputLength == 0U) {
        return;
    }
    RememberCommand(ui.input);
    if (ui.input[0] == '/') {
        LocalCommand();
    } else {
        SendLine(fd, ui.input, true);
    }
    ui.input[0] = '\0';
    ui.inputLength = ui.cursor = 0U;
    ui.recallPos = -1;
}

static void HandleKey(int key, int fd)
{
    if (key == '\n' || key == '\r' || key == KEY_ENTER) {
        SubmitInput(fd);
    } else if (key == KEY_UP) {
        if (ui.recallCount == 0U || ui.recallPos == 0) {
            beep();
            return;
        }
        if (ui.recallPos < 0) {
            CopyText(ui.draft, sizeof ui.draft, ui.input);
            ui.recallPos = (long)ui.recallCount - 1;
        } else {
            --ui.recallPos;
        }
        SetInput(ui.recall[ui.recallPos]);
    } else if (key == KEY_DOWN) {
        if (ui.recallPos < 0) {
            return;
        }
        if ((size_t)ui.recallPos + 1U < ui.recallCount) {
            ++ui.recallPos;
            SetInput(ui.recall[ui.recallPos]);
        } else {
            ui.recallPos = -1;
            SetInput(ui.draft);
        }
    } else if (key == KEY_BACKSPACE || key == 127 || key == 8) {
        if (ui.cursor > 0U) {
            memmove(ui.input + ui.cursor - 1U, ui.input + ui.cursor,
                    ui.inputLength - ui.cursor + 1U);
            --ui.cursor;
            --ui.inputLength;
        }
    } else if (key == KEY_DC) {
        if (ui.cursor < ui.inputLength) {
            memmove(ui.input + ui.cursor, ui.input + ui.cursor + 1U, ui.inputLength - ui.cursor);
            --ui.inputLength;
        }
    } else if (key == KEY_LEFT && ui.cursor > 0U) {
        --ui.cursor;
    } else if (key == KEY_RIGHT && ui.cursor < ui.inputLength) {
        ++ui.cursor;
    } else if (key == KEY_HOME) {
        ui.cursor = 0U;
    } else if (key == KEY_END) {
        ui.cursor = ui.inputLength;
        if (ui.inputLength == 0U) {
            ui.scrollBack = 0U;
        }
    } else if (key == KEY_PPAGE) {
        const size_t maximum = ui.logCount > 0U ? ui.logCount - 1U : 0U;
        ui.scrollBack += 5U;
        if (ui.scrollBack > maximum) {
            ui.scrollBack = maximum;
        }
    } else if (key == KEY_NPAGE) {
        ui.scrollBack = ui.scrollBack > 5U ? ui.scrollBack - 5U : 0U;
    } else if (key == 21) {     /* Ctrl+U */
        ui.input[0] = '\0';
        ui.inputLength = ui.cursor = 0U;
    } else if (key == 12 || key == KEY_RESIZE) {    /* Ctrl+L or a resize */
        clearok(stdscr, TRUE);
    } else if (key >= 32 && key <= 126) {
        if (ui.inputLength + 1U < INPUT_SIZE) {
            memmove(ui.input + ui.cursor + 1U, ui.input + ui.cursor,
                    ui.inputLength - ui.cursor + 1U);
            ui.input[ui.cursor++] = (char)key;
            ++ui.inputLength;
        } else {
            beep();
        }
    }
}

/* Reads every waiting key (non-blocking). Returns true if there was one. */
static bool DashboardKeys(int fd)
{
    bool any = false;
    int key;
    for (unsigned int count = 0U; count < 256U && !ui.quit && (key = getch()) != ERR; ++count) {
        HandleKey(key, fd);
        any = true;
    }
    return any;
}

static bool DashboardStart(void)
{
    if (newterm(NULL, stdout, stdin) == NULL) {
        return false;
    }
    cbreak();
    noecho();
    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);
    curs_set(1);
    set_escdelay(25);
    ui.colors = has_colors();
    if (ui.colors) {
        start_color();
        const int background = use_default_colors() == OK ? -1 : COLOR_BLACK;
        init_pair(PAIR_GREEN, COLOR_GREEN, (short)background);
        init_pair(PAIR_YELLOW, COLOR_YELLOW, (short)background);
        init_pair(PAIR_RED, COLOR_RED, (short)background);
        init_pair(PAIR_CYAN, COLOR_CYAN, (short)background);
    }
    ui.on = true;
    return true;
}

static void DashboardStop(void)
{
    if (ui.on) {
        endwin();
        ui.on = false;
    }
}

/* After a test: keep the result on screen for a moment (any key skips). */
static void HoldDashboard(double seconds)
{
    const double until = NowSeconds() + seconds;
    flushinp();
    while (NowSeconds() < until && !stopRequested) {
        DrawScreen();
        struct pollfd keyboard = { .fd = STDIN_FILENO, .events = POLLIN };
        if (poll(&keyboard, 1, 100) > 0 && getch() != ERR) {
            break;
        }
    }
}

static void PrintUsage(const char *program)
{
    fprintf(stderr,
            "Usage: %s [--plain] DEVICE [normal|burst|pause|slow] [LOGFILE]\n"
            "       %s [--plain] --replay FILE [normal|burst|pause|slow] [LOGFILE]\n"
            "--plain: line-by-line output instead of the ncurses dashboard.\n",
            program, program);
}

int main(int argc, char *argv[])
{
    bool replay = false;
    bool plain = false;
    int arg = 1;
    /* Options come first, in any order. */
    while (arg < argc && argv[arg][0] == '-' && argv[arg][1] == '-') {
        if (strcmp(argv[arg], "--replay") == 0) {
            replay = true;
        } else if (strcmp(argv[arg], "--plain") == 0) {
            plain = true;
        } else {
            PrintUsage(argv[0]);
            return EXIT_FAILURE;
        }
        ++arg;
    }
    const int rest = argc - arg;        /* DEVICE or FILE, [test], [LOGFILE] */
    if (rest < 1 || rest > 3) {
        PrintUsage(argv[0]);
        return EXIT_FAILURE;
    }
    const char *source = argv[arg];
    const Test *test = NULL;
    if (rest >= 2) {
        for (size_t i = 0; i < sizeof tests / sizeof tests[0]; ++i) {
            if (strcmp(argv[arg + 1], tests[i].name) == 0) {
                test = &tests[i];
            }
        }
        if (test == NULL) {
            fprintf(stderr, "Unknown test '%s'. Use normal, burst, pause or slow.\n", argv[arg + 1]);
            return EXIT_FAILURE;
        }
    }
    /* Default: in the tool's project folder (set by CMake). A replay writes
     * its own file so it never overwrites the log of a real test. */
    const char *logName = rest == 3 ? argv[arg + 2]
                        : replay ? DIAG_LOG_DIR "/replay_log.csv"
                        : DIAG_LOG_DIR "/diag_log.csv";

    struct sigaction stopAction = { .sa_handler = RequestStop };
    sigemptyset(&stopAction.sa_mask);
    sigaction(SIGINT, &stopAction, NULL);
    sigaction(SIGTERM, &stopAction, NULL);

    int fd = -1;
    FILE *replayFile = NULL;
    if (replay) {
        replayFile = fopen(source, "r");
        if (replayFile == NULL) {
            perror(source);
            return EXIT_FAILURE;
        }
    } else {
        fd = OpenSerial(source);
        if (fd < 0) {
            perror(source);
            return EXIT_FAILURE;
        }
    }
    logFile = fopen(logName, "w");
    if (logFile == NULL) {
        perror(logName);
        if (replayFile != NULL) {
            fclose(replayFile);
        }
        if (fd >= 0) {
            close(fd);
        }
        return EXIT_FAILURE;
    }
    fprintf(logFile, "host_time_s,seq,min,max,avg,rateHz,ageUs\n");

    /* The dashboard needs a terminal on both sides; otherwise plain output. */
    if (!plain && isatty(STDIN_FILENO) && isatty(STDOUT_FILENO) && !DashboardStart()) {
        fprintf(stderr, "Cannot start the dashboard (check TERM): using plain output.\n");
    }
    ui.source = source;
    ui.replay = replay;
    ui.test = test;

    if (replay) {
        Out(STYLE_NOTE, "diag_tool replaying %s (simulated time), saving D lines to %s.\n",
            source, logName);
    } else {
        Out(STYLE_NOTE, "diag_tool on %s at 115200 baud, saving D lines to %s.\n", source, logName);
    }
    if (test == NULL) {
        if (ui.on) {
            Out(STYLE_NOTE, "Interactive. Type DIAG commands below; /help lists them, /quit exits.\n");
        } else if (!replay) {
            printf("Interactive. Type a command and Enter, e.g. DIAG BURST, DIAG PAUSE 1000,\n"
                   "DIAG SLOW 20, DIAG SLOW 0, DIAG OFF, DIAG ON, DIAG SPIN (polling build).\n"
                   "Type v to show every D line. Ctrl+C to stop.\n");
        }
    } else {
        Out(STYLE_NOTE, "Running the '%s' test for %.0f s, then %.0f s for a final S line. "
            "%s to stop early.\n", test->name, test->duration, FINAL_WAIT_S,
            ui.on ? "/quit or Ctrl+C" : "Ctrl+C");
    }
    fflush(stdout);

    srand((unsigned int)time(NULL) ^ (unsigned int)getpid());
    const double realStart = NowSeconds();
    const double start = replay ? 0.0 : realStart;
    double replayNow = 0.0;             /* Simulated time in replay mode. */
    double nextSensor = 0.0;
    double nextSummary = 1.0;
    double lastDraw = -1.0;
    bool waitAnnounced = false;
    char rxLine[LINE_MAX_LENGTH];
    size_t rxLength = 0;

    while (!stopRequested && !ui.quit) {
        const double now = replay ? replayNow : NowSeconds() - start;
        ui.now = now;
        if (!replay && now >= nextSensor) {
            char sensor[32];
            snprintf(sensor, sizeof sensor, "SENSOR %d %d", 1 + rand() % 100, 1 + rand() % 100);
            SendLine(fd, sensor, false);
            nextSensor += 0.1;
        }
        while (now >= nextSummary) {
            PrintSecondSummary(nextSummary);
            nextSummary += 1.0;
        }
        if (test != NULL) {
            while (ui.nextCommand < test->commandCount && now >= test->commands[ui.nextCommand].at) {
                SendLine(fd, test->commands[ui.nextCommand].command, true);
                ++ui.nextCommand;
            }
            if (!waitAnnounced && now >= test->duration) {
                waitAnnounced = true;
                Out(STYLE_NOTE, "Test time over, waiting %.0f s for a final S line.\n", FINAL_WAIT_S);
            }
            if (now >= test->duration + FINAL_WAIT_S) {
                break;
            }
        }
        if (ui.on) {
            const bool typed = DashboardKeys(fd);
            if (ui.quit) {
                break;
            }
            if (typed || NowSeconds() - lastDraw >= 0.05) {
                DrawScreen();
                lastDraw = NowSeconds();
            }
        }

        if (replay) {
            struct pollfd keyboard = { .fd = STDIN_FILENO, .events = POLLIN };
            if (ui.replayDone) {
                poll(&keyboard, 1, 50);         /* File done: the dashboard stays open. */
                continue;
            }
            if (ui.on) {
                /* The dashboard replays at the pace of the data. */
                const double ahead = replayNow - (NowSeconds() - realStart);
                if (ahead > 0.0) {
                    poll(&keyboard, 1, ahead < 0.05 ? (int)(ahead * 1000.0) + 1 : 50);
                    continue;
                }
            }
            char line[LINE_MAX_LENGTH];
            if (fgets(line, sizeof line, replayFile) == NULL) {
                Out(STYLE_NOTE, "End of replay file at %.3f s (simulated).\n", replayNow);
                if (ui.on && test == NULL) {
                    ui.replayDone = true;
                    Out(STYLE_NOTE, "Type /quit to leave and print the measurements.\n");
                    continue;
                }
                break;
            }
            line[strcspn(line, "\r\n")] = '\0';
            if (line[0] != '\0' && HandleBoardLine(line, now, ui.verbose && !ui.on) == LINE_RECORD) {
                /* One block per record: 64 samples at the record's rate. */
                replayNow += (double)SAMPLES_PER_BLOCK / (double)(ev.rateHz > 0 ? ev.rateHz : 4000);
            }
            continue;
        }

        struct pollfd fds[2] = {
            { .fd = fd, .events = POLLIN },
            { .fd = STDIN_FILENO, .events = POLLIN },
        };
        const int ready = poll(fds, ui.on || test == NULL ? 2 : 1, 10);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            Out(STYLE_LOSS, "poll: %s\n", strerror(errno));
            break;
        }
        if ((fds[0].revents & POLLIN) != 0) {
            char buffer[512];
            const ssize_t n = read(fd, buffer, sizeof buffer);
            for (ssize_t i = 0; i < n; ++i) {
                const char c = buffer[i];
                if (c == '\n') {
                    if (rxLength > 0 && rxLine[rxLength - 1] == '\r') {
                        --rxLength;
                    }
                    rxLine[rxLength] = '\0';
                    if (rxLength > 0) {
                        HandleBoardLine(rxLine, NowSeconds() - start, ui.verbose && !ui.on);
                    }
                    rxLength = 0;
                } else if (rxLength < sizeof rxLine - 1) {
                    rxLine[rxLength++] = c;
                }
            }
        }
        if (!ui.on && test == NULL && (fds[1].revents & POLLIN) != 0) {
            char typed[LINE_MAX_LENGTH];
            if (fgets(typed, sizeof typed, stdin) == NULL) {
                break;
            }
            typed[strcspn(typed, "\r\n")] = '\0';
            if (strcmp(typed, "v") == 0) {
                ui.verbose = !ui.verbose;
            } else if (typed[0] != '\0') {
                SendLine(fd, typed, true);
            }
        }
    }

    bool pass = true;
    if (ui.on) {
        if (test != NULL) {
            /* The result in the event log first, then the full summary on stdout. */
            ui.passed = Verdict(test, replay);
            ui.finished = true;
            Out(STYLE_NOTE, "Leaving the dashboard in 4 s (any key: now). "
                "The full summary is printed on the terminal.\n");
            HoldDashboard(4.0);
        }
        DashboardStop();
    }
    if (test != NULL) {
        pass = Verdict(test, replay);
    } else {
        printf("\nrecords %lu, S lines %lu, broken lines %lu\n",
               ev.records, ev.statusLines, ev.brokenLines);
        PrintMeasurements();
    }
    fclose(logFile);
    if (replayFile != NULL) {
        fclose(replayFile);
    }
    if (fd >= 0) {
        close(fd);
    }
    free(ev.ages);
    return pass ? EXIT_SUCCESS : EXIT_FAILURE;
}
