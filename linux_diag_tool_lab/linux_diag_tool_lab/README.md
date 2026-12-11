# Lab 5 Linux diag tool (Task 4 version)

One program owns the CH340 serial port (only one program can open it at a
time), so this tool replaces the Lab 4 `sensor_sim`. It:

1. keeps sending `SENSOR A B` every 100 ms, so the Lab 4 thermal task keeps working,
2. sends `DIAG` commands, typed or scripted,
3. reads every `D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs>` line, checks the
   sequence numbers and ages on the laptop, and logs each one to
   `diag_log.csv` (in this folder),
4. reads the `S <variant> clk=... ... gapmax=...` status line (once per
   second) and prints the board counters.

## Laptop-side checks

Counted from the first `seq` received:

- **missing**: gaps in `seq` (a jump from 170 to 174 counts 3),
- **repeated**: a `seq` equal to or lower than the last one seen (duplicated
  or reordered); the last seen `seq` is not moved back,
- **max age** and the number of **stale** records (`ageUs` > 32000).

Each gap, repeat and stale record is printed as a `!` line (the first 30 of them).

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

```bash
cd path of linux_diag_tool_lab
cmake -S . -B build -DCMAKE_C_COMPILER=gcc
cmake --build build
./build/diag_tool /dev/ttyUSB0
```

The port runs at **115200 baud** (Lab 4 used 9600). Reset the board, wait for
RED1 to blink, then start the tool.

## Interactive mode

`./build/diag_tool /dev/ttyUSB0` prints one summary line per second (records
per second, laptop missing/repeated/max age), every `S` line's counters, and
every `ACK` and `ERR` line. Type a command and press Enter: `DIAG BURST`,
`DIAG PAUSE 1000`, `DIAG SLOW 20`, `DIAG SLOW 0`, `DIAG OFF`, `DIAG ON`,
`DIAG SPIN` (polling build). Type `v` to also print every `D` line. Ctrl+C
prints the measurements.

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
./build/diag_tool --replay samples/replay_sample.txt            # just parse and report
./build/diag_tool --replay samples/replay_sample.txt pause      # run a test's checks on it
```

Reads board lines from a text file instead of the serial port. Time is
simulated: each `D` line advances it by one block (64 / `rateHz` s). Test
commands are printed but not sent. The log goes to `replay_log.csv` unless a
log file is given, so a replay never overwrites `diag_log.csv`.

`samples/replay_sample.txt` has a cut line, a gap of 3 (171..173), three
stale records, a repeated and a reordered `seq`, an `ACK` and an `ERR`, and
four `S` lines with `ovf` going from 0 to 3. `pause` and `burst` pass on it.
`normal` fails, as it should.
