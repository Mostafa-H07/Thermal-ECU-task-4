# Lab 5 Linux diag tool (Task 4 version)

One program owns the CH340 serial port (only one program can open it at a
time), so this tool replaces the Lab 4 `sensor_sim`. It:

1. keeps sending `SENSOR A B` every 100 ms, so the Lab 4 thermal task keeps working,
2. sends `DIAG` commands, typed or scripted,
3. reads every `D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs>` line, checks the
   sequence numbers and ages on the laptop, and logs each one to
   `diag_log.csv` (in this folder),
4. reads the `S <variant> clk=... ... gapmax=...` status line (once per
   second) and shows the board counters.

By default it runs as a live ncurses dashboard (see below). `--plain` gives
line-by-line output instead. Plain output is also used automatically when
stdin or stdout is not a terminal, for example when the output is piped to a file.

## Laptop-side checks

Counted from the first `seq` received:

- **missing**: gaps in `seq` (a jump from 170 to 174 counts 3),
- **repeated**: a `seq` equal to or lower than the last one seen (duplicated
  or reordered); the last seen `seq` is not moved back,
- **max age** and the number of **stale** records (`ageUs` > 32000).

Each gap, repeat and stale record goes to the dashboard's event log, with
its `seq` numbers. With `--plain` they are printed as `!` lines, the first 30 of them.

The `S` line is parsed generically (`key=value` pairs; `variant` and `clk` as
text), so new keys show up without changing the tool.

## CSV columns (`diag_log.csv`)

| Column | Meaning |
| --- | --- |
| `host_time_s` | Laptop time when the line arrived, in s since the tool started (simulated time in `--replay`) |
| `seq` | Block sequence number |
| `min`, `max`, `avg` | Block summary |
| `rateHz` | Sample rate (4000, 8000 during BURST) |
| `ageUs` | Block READY to line sent, in µs (board) |

## Build and run in WSL

The dashboard needs the ncurses headers (`sudo apt install libncurses-dev`).

```bash
cd path of linux_diag_tool_lab
cmake -S . -B build -DCMAKE_C_COMPILER=gcc
cmake --build build
./build/diag_tool /dev/ttyUSB0
```

The port runs at **115200 baud** (Lab 4 used 9600). Reset the board, wait for
RED1 to blink, then start the tool.

Options go before the device: `diag_tool [--plain] [--replay] DEVICE|FILE [test] [LOGFILE]`.

## Interactive mode: the dashboard

`./build/diag_tool /dev/ttyUSB0` opens a live dashboard. It is built like the
Task 3 thermal terminal: one `poll()` loop with non-blocking serial and
keyboard, and no threads. Use a terminal of at least 120 columns.

```
diag_tool | /dev/ttyUSB0 | 115200 8N1 | LIVE | pipeline clk=HSE | 62 D lines/s | TEST pause 5/8 s, 3 s left
Ring    occ  0/16 [................]  hw 16/16   prod 375  cons 375
Stream  rate 4000 Hz  meas 4032 (board) | 52.9 rec/s 1689 B/s (laptop) | seq 397 | age 3133 now / 990209 max us
Losses  board: ovf 46 dmaovr 0 disc 0 skip 0 own 0 | laptop: miss 46 dup 0 stale 16 | board: miss 46 dup 0
Timing  cb 3  lat 12  proc 35  gapmin 15994  gapmax 16005  jitter 11 us
Last D  hidden (/v shows it)
──────────────────────────────────────────────────────────────────────────────
   3.003 s  TX DIAG PAUSE 1000
   3.003 s  RX ACK DIAG PAUSE 1000
   3.465 s  board ovf 0 -> 12 (+12)
   3.998 s  stale: seq 285 age 990209 us > 32000 us
   4.052 s  gap: seq 347 after 300, 46 missing
┌ Command: Enter sends, Up/Down recall, PgUp/PgDn scroll the log, /quit exits ┐
│>                                                                            │
└─────────────────────────────────────────────────────────────────────────────┘
```

- **Panel (top):**
  - **Header:** port, link settings, LIVE (a D line in the last second) or NO DATA, variant and clk, D lines per second. During a scripted test it adds the test name and a countdown to the end and to the next command.
  - **Ring:** occupancy and high-water mark out of 16, plus `prod`/`cons`.
  - **Stream:** board `rate` and `meas`, laptop records/s and bytes/s, last seq, and age now and max.
  - **Losses:** board `ovf dmaovr disc skip own` next to the laptop's miss, dup and stale counts, and the board's own `miss dup`. Board values are totals since reset; `(+n)` shows the change during this run when it differs.
  - **Timing:** `cb lat proc gapmin gapmax` and jitter = gapmax − gapmin.
- **Event log (middle):** sent commands, `ACK`/`ERR` replies, each gap, repeat and stale record (with seq numbers), changes of `ovf disc skip dmaovr own`, broken lines, and PASS/FAIL lines. Colours: green is OK, yellow a warning (ERR, stale, broken line), red a loss or FAIL.
- **Command box (bottom):** Enter sends a line to the board as typed. Up/Down recall earlier commands, PgUp/PgDn scroll the log (End on empty input returns to live), Ctrl+U clears the line.
- **Local commands:** `/v` shows the last D line in the panel, `/help`, `/clear`, `/quit` (Ctrl+C works too).

When you quit, the tool leaves ncurses and prints the measurements on the terminal.

`--plain` gives the old line-by-line output instead. It prints one summary
line per second, every `S` line, and every `ACK`/`ERR` line. Type a command
and press Enter, type `v` to print every `D` line, and press Ctrl+C to stop.

## Scripted tests

Reset the board before each test, because the board's counters are totals
since reset. The tool compares the laptop counts with board counter
**deltas** between the first and the last `S` line of the run. After the test
time it waits 2 s more, so a final `S` line arrives.

| Command | What it does | PASS when |
| --- | --- | --- |
| `./build/diag_tool /dev/ttyUSB0 normal` | 2 s settle, then 60 s at NORMAL | 0 missing, 0 repeated, max age < 32000 µs, hw < 12, measured rate 3900..4100 Hz (records/s × 64, first second skipped) |
| `./build/diag_tool /dev/ttyUSB0 burst` | Waits 3 s, sends `DIAG BURST` (8 kHz for 10 s), runs until 5 s after the burst ends | laptop missing == board Δovf + Δdisc + Δskip |
| `./build/diag_tool /dev/ttyUSB0 pause` | Waits 3 s, sends `DIAG PAUSE 1000`, runs 5 s more | laptop missing == board Δovf |
| `./build/diag_tool /dev/ttyUSB0 slow` | `DIAG SLOW 20` for 5 s, then `DIAG SLOW 0` | laptop missing == board Δovf + Δdisc + Δskip |

The tests run inside the dashboard. The header shows a countdown to the end
of the test and to the next scripted command. When the test ends, the
PASS/FAIL lines appear in the event log for 4 seconds; press any key to
skip this. Then the tool leaves ncurses and prints the full summary below on
the normal terminal, ready to copy into the report. With `--plain`, the
summary is printed directly.

Each test also needs at least one `D` record and two `S` lines. It ends with
one `[PASS]`/`[FAIL]` line per check, with the measured values, and a
`RESULT <test>: PASS|FAIL` line. The exit code is 0 on PASS and 1 on FAIL. The spec calls
the limits guidelines, so a result just outside a range can still be
explained with the numbers. A warning is printed if the board did not answer
the test's commands with `ACK DIAG`.

Before the checks, every test prints the values for the report's
measurements table:

- throughput: records/s (average and peak second) and bytes/s (records/s × average `D` line length including `\r\n`),
- backlog: largest `hw` during the run and `hw` at the end,
- age: max and median `ageUs` (laptop), and the board's `age`,
- jitter: `gapmax - gapmin` from the last `S` line,
- losses: Δ`ovf`, Δ`miss`, Δ`disc`, Δ`skip` (and Δ`dmaovr`, Δ`dup`, Δ`own`), and the laptop missing and repeated counts.

Laptop rates use the laptop clock. Check the WSL clock first (see the task sheet).

Save each test's log for the hand-in, for example
`./build/diag_tool /dev/ttyUSB0 burst burst.csv` (the last argument is the
log file).

## Replay (no board needed)

```bash
./build/diag_tool --replay samples/replay_sample.txt                # dashboard, /quit when done
./build/diag_tool --replay samples/replay_sample.txt pause          # run a test's checks on it
./build/diag_tool --plain --replay samples/replay_sample.txt pause  # same, plain output at once
```

Reads board lines from a text file instead of the serial port. Time is
simulated: each `D` line advances it by one block (64 / `rateHz` s). The
dashboard replays at that pace, so a 2 s file takes 2 s; `--plain` reads the
whole file at once. Commands are shown but not sent. The log goes to
`replay_log.csv` unless a log file is given, so a replay never overwrites
`diag_log.csv`.

`samples/replay_sample.txt` has a cut line, a gap of 3 (171..173), three
stale records, a repeated and a reordered `seq`, an `ACK` and an `ERR`, and
four `S` lines with `ovf` going from 0 to 3. `pause` and `burst` pass on it.
`normal` fails, as it should.

## Fake board (no board needed, live)

`tools/fake_board.py` (Python 3, standard library only) is a rough model of
the Task 4 firmware on a pseudo-terminal:

- 64-sample blocks at 4 kHz (8 kHz for 10 s after `DIAG BURST`), with sequence numbers,
- a 16-slot ring with drop-newest overflow (`ovf`),
- Telemetry every 5 ms, and one `S` line per second,
- `DIAG PAUSE <ms>` (counted in `ovf`) and `DIAG SLOW <ms>` (`skip`),
- output paced at 115200 baud.

```bash
python3 tools/fake_board.py            # prints e.g. /dev/pts/7, keep it running
./build/diag_tool /dev/pts/7 pause     # in a second terminal
```

`--glitch` adds a repeated record and a cut line every 7 s. All four tests
pass against it. Its numbers are only a model: the report needs the real
board's numbers.
