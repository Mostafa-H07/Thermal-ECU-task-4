/* Lab 5 Linux tool, Task 4 version: one program owns the serial port and
 * does four jobs.
 *
 *  1. Keeps the Lab 4 thermal input alive: sends "SENSOR A B" every 100 ms.
 *  2. Sends DIAG commands: typed on the keyboard, or by a scripted test.
 *  3. Reads the D lines (D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs>), checks
 *     the sequence numbers and ages on the laptop (missing, repeated, stale)
 *     and logs every field to a CSV file with a laptop timestamp.
 *  4. Reads the S status line (once per second) and prints the board counters.
 *
 * The board counters are totals since reset, so the tests compare DELTAS
 * between the first and the last S line of the run.
 *
 * Usage:
 *   diag_tool DEVICE [normal|burst|pause|slow] [LOGFILE]
 *   diag_tool --replay FILE [normal|burst|pause|slow] [LOGFILE]
 *
 *   no test name : interactive; type DIAG commands, Ctrl+C to stop.
 *   normal       : 60 s at NORMAL; no loss, age, high-water and rate checks.
 *   burst        : DIAG BURST after 3 s, runs until 5 s after the burst ends.
 *   pause        : DIAG PAUSE 1000 after 3 s, runs 5 s more.
 *   slow         : DIAG SLOW 20 for 5 s (a slow consumer), then DIAG SLOW 0.
 *   --replay     : reads board lines from a text file instead of the serial
 *                  port (no board needed). Time is simulated: each D line
 *                  advances it by one block (64 / rateHz s). Commands are
 *                  printed but not sent. */
#include <errno.h>
#include <fcntl.h>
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
#define MAX_PRINTED_EVENTS 30    /* Gap / repeat / stale lines printed per run. */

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

/* fd < 0 means replay mode: the command is only printed. */
static void SendLine(int fd, const char *text, bool echo)
{
    if (fd < 0) {
        if (echo) {
            printf("TX (replay, not sent) %s\n", text);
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
            perror("serial write");
            return;
        }
    }
    if (echo) {
        printf("TX %s\n", text);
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

__attribute__((format(printf, 2, 3)))
static void NoteEvent(double t, const char *format, ...)
{
    ++ev.eventsPrinted;
    if (ev.eventsPrinted > MAX_PRINTED_EVENTS) {
        if (ev.eventsPrinted == MAX_PRINTED_EVENTS + 1) {
            printf("   ! (more gaps / repeats / stale records: not printed, see the totals)\n");
        }
        return;
    }
    va_list args;
    va_start(args, format);
    printf("   ! %8.3f s  ", t);
    vprintf(format, args);
    printf("\n");
    va_end(args);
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
        NoteEvent(t, "repeated/reordered: seq %lu after %lu", seq, ev.lastSeq);
    } else {
        if (seq > ev.lastSeq + 1) {
            const unsigned long gap = seq - ev.lastSeq - 1;
            ev.missing += gap;
            NoteEvent(t, "gap: seq %lu after %lu, %lu missing", seq, ev.lastSeq, gap);
        }
        ev.lastSeq = seq;
    }

    if (ageUs > ev.maxAgeUs) {
        ev.maxAgeUs = ageUs;
    }
    if (ageUs > STALE_AGE_US) {
        ++ev.staleRecords;
        NoteEvent(t, "stale: seq %lu age %lu us > %lu us", seq, ageUs, STALE_AGE_US);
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
        HandleRecord(seq, ageUs, t);
        return LINE_RECORD;
    }
    if (line[0] == 'S' && line[1] == ' ') {
        StatusLine status;
        if (ParseStatusLine(line, &status)) {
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
            PrintStatus(&status);
            return LINE_STATUS;
        }
    }
    if (strncmp(line, "ACK", 3) == 0 || strncmp(line, "ERR", 3) == 0) {
        if (strncmp(line, "ACK DIAG", 8) == 0) {
            ++ev.acks;
        } else if (strncmp(line, "ERR DIAG", 8) == 0) {
            ++ev.errs;
        }
        printf("RX %s\n", line);
        return LINE_REPLY;
    }
    /* Anything else arrived cut or garbled (USB/WSL), or is not from this firmware. */
    ++ev.brokenLines;
    printf("RX (broken line) %s\n", line);
    return LINE_BROKEN;
}

static void PrintSecondSummary(double t)
{
    if (ev.recordsThisSecond > ev.peakRecordsPerSecond) {
        ev.peakRecordsPerSecond = ev.recordsThisSecond;
    }
    /* Expected: rate / 64 blocks per second (62.5 at 4000 Hz). */
    printf("%5.0f s  %lu rec/s (expected %.1f)  seq %lu  min %lu max %lu avg %lu  rate %lu Hz | "
           "laptop: missing %lu repeated %lu max age %lu us stale %lu broken %lu\n",
           t, ev.recordsThisSecond, (double)ev.rateHz / SAMPLES_PER_BLOCK, ev.seq,
           ev.minValue, ev.maxValue, ev.avgValue, ev.rateHz,
           ev.missing, ev.repeated, ev.maxAgeUs, ev.staleRecords, ev.brokenLines);
    ev.recordsThisSecond = 0;
    fflush(stdout);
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
        printf(" %s %+lld", key, delta);
    } else {
        printf(" %s n/a", key);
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

/* Everything the report's measurements table needs. */
static void PrintMeasurements(void)
{
    const double perSecond = RecordsPerSecond();
    const double lineBytes = ev.records > 0 ? (double)ev.dLineBytes / (double)ev.records : 0.0;
    long long value, gapMin, gapMax;

    printf("--- measurements (for the report table) ---\n");
    printf("throughput  (laptop) %.1f rec/s average over %.1f s, peak %lu rec/s in one second\n",
           perSecond, ev.lastRecordTime - ev.firstRecordTime, ev.peakRecordsPerSecond);
    printf("                     %.0f B/s average, peak %.0f B/s (D line %.1f B incl. \\r\\n)\n",
           perSecond * lineBytes, (double)ev.peakRecordsPerSecond * lineBytes, lineBytes);
    if (ev.haveHw && StatusValue(&ev.lastStatus, "hw", &value)) {
        printf("backlog hw  (board)  largest %lld during the run, %lld at the end (of 16)\n",
               ev.maxHw, value);
    } else {
        printf("backlog hw  (board)  n/a (no hw in the S lines)\n");
    }
    printf("age         (laptop) max %lu us, median %.0f us over %zu records, %lu above %lu us\n",
           ev.maxAgeUs, MedianAge(), ev.ageCount, ev.staleRecords, STALE_AGE_US);
    if (ev.statusLines > 0 && StatusValue(&ev.lastStatus, "age", &value)) {
        printf("age         (board)  max %lld us (S line age=)\n", value);
    }
    if (ev.statusLines > 0 && StatusValue(&ev.lastStatus, "gapmin", &gapMin)
        && StatusValue(&ev.lastStatus, "gapmax", &gapMax)) {
        printf("jitter      (board)  gapmax - gapmin = %lld - %lld = %lld us (last S line)\n",
               gapMax, gapMin, gapMax - gapMin);
    } else {
        printf("jitter      (board)  n/a (no gapmin/gapmax in the S lines)\n");
    }
    printf("losses      (board)  deltas over %lu S lines:", ev.statusLines);
    PrintDelta("ovf");
    PrintDelta("miss");
    PrintDelta("disc");
    PrintDelta("skip");
    printf("  (also");
    PrintDelta("dmaovr");
    PrintDelta("dup");
    PrintDelta("own");
    printf(")\n");
    printf("losses      (laptop) missing %lu, repeated %lu, broken lines %lu\n",
           ev.missing, ev.repeated, ev.brokenLines);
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

__attribute__((format(printf, 2, 3)))
static bool Check(bool ok, const char *format, ...)
{
    va_list args;
    va_start(args, format);
    printf("  [%s] ", ok ? "PASS" : "FAIL");
    vprintf(format, args);
    printf("\n");
    va_end(args);
    return ok;
}

static bool Verdict(const Test *test, bool replay)
{
    printf("\n===== %s test result =====\n", test->name);
    PrintMeasurements();
    printf("--- checks (the limits are guidelines: see the measured values) ---\n");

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
            printf("  info: board Telemetry saw miss %+lld, laptop saw %lu missing, "
                   "%lu repeated\n", boardMiss, ev.missing, ev.repeated);
        }
        if (strcmp(test->name, "burst") == 0) {
            printf("  info: highest rateHz in the D lines %lu (8000 during BURST)\n", ev.maxRateHz);
        }
    }

    if (!replay && test->commandCount > 0
        && (ev.acks < (unsigned long)test->commandCount || ev.errs > 0)) {
        printf("  WARNING: sent %d DIAG command(s), got %lu ACK DIAG and %lu ERR DIAG: "
               "the test may not have run as planned.\n", test->commandCount, ev.acks, ev.errs);
    }
    printf("RESULT %s: %s\n", test->name, pass ? "PASS" : "FAIL");
    printf("Reset the board before each test: its counters are totals since reset.\n");
    return pass;
}

static void PrintUsage(const char *program)
{
    fprintf(stderr,
            "Usage: %s DEVICE [normal|burst|pause|slow] [LOGFILE]\n"
            "       %s --replay FILE [normal|burst|pause|slow] [LOGFILE]\n",
            program, program);
}

int main(int argc, char *argv[])
{
    bool replay = false;
    int arg = 1;
    if (argc >= 2 && strcmp(argv[1], "--replay") == 0) {
        replay = true;
        arg = 2;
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

    if (replay) {
        printf("diag_tool replaying %s (simulated time), saving D lines to %s.\n", source, logName);
    } else {
        printf("diag_tool on %s at 115200 baud, saving D lines to %s.\n", source, logName);
    }
    if (test == NULL) {
        if (!replay) {
            printf("Interactive. Type a command and Enter, e.g. DIAG BURST, DIAG PAUSE 1000,\n"
                   "DIAG SLOW 20, DIAG SLOW 0, DIAG OFF, DIAG ON, DIAG SPIN (polling build).\n"
                   "Type v to show every D line. Ctrl+C to stop.\n");
        }
    } else {
        printf("Running the '%s' test for %.0f s, then %.0f s for a final S line. "
               "Ctrl+C to stop early.\n", test->name, test->duration, FINAL_WAIT_S);
    }
    fflush(stdout);

    srand((unsigned int)time(NULL) ^ (unsigned int)getpid());
    const double start = replay ? 0.0 : NowSeconds();
    double replayNow = 0.0;             /* Simulated time in replay mode. */
    double nextSensor = 0.0;
    double nextSummary = 1.0;
    int nextCommand = 0;
    bool waitAnnounced = false;
    bool verbose = false;
    char rxLine[LINE_MAX_LENGTH];
    size_t rxLength = 0;

    while (!stopRequested) {
        const double now = replay ? replayNow : NowSeconds() - start;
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
            while (nextCommand < test->commandCount && now >= test->commands[nextCommand].at) {
                SendLine(fd, test->commands[nextCommand].command, true);
                ++nextCommand;
            }
            if (!waitAnnounced && now >= test->duration) {
                waitAnnounced = true;
                printf("Test time over, waiting %.0f s for a final S line.\n", FINAL_WAIT_S);
            }
            if (now >= test->duration + FINAL_WAIT_S) {
                break;
            }
        }

        if (replay) {
            char line[LINE_MAX_LENGTH];
            if (fgets(line, sizeof line, replayFile) == NULL) {
                printf("End of replay file at %.3f s (simulated).\n", replayNow);
                break;
            }
            line[strcspn(line, "\r\n")] = '\0';
            if (line[0] != '\0' && HandleBoardLine(line, now, verbose) == LINE_RECORD) {
                /* One block per record: 64 samples at the record's rate. */
                replayNow += (double)SAMPLES_PER_BLOCK / (double)(ev.rateHz > 0 ? ev.rateHz : 4000);
            }
            continue;
        }

        struct pollfd fds[2] = {
            { .fd = fd, .events = POLLIN },
            { .fd = STDIN_FILENO, .events = POLLIN },
        };
        const int ready = poll(fds, test == NULL ? 2 : 1, 10);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("poll");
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
                        HandleBoardLine(rxLine, NowSeconds() - start, verbose);
                    }
                    rxLength = 0;
                } else if (rxLength < sizeof rxLine - 1) {
                    rxLine[rxLength++] = c;
                }
            }
        }
        if (test == NULL && (fds[1].revents & POLLIN) != 0) {
            char typed[LINE_MAX_LENGTH];
            if (fgets(typed, sizeof typed, stdin) == NULL) {
                break;
            }
            typed[strcspn(typed, "\r\n")] = '\0';
            if (strcmp(typed, "v") == 0) {
                verbose = !verbose;
            } else if (typed[0] != '\0') {
                SendLine(fd, typed, true);
            }
        }
    }

    bool pass = true;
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
