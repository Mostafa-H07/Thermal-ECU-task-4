# Lab 5 firmware (lab version): event-driven acquisition with a ping-pong buffer

Built on the Lab 4 project. The Lab 4 system still runs unchanged:
`SensorRx` receives `SENSOR A B` lines from the laptop and the state-machine
`ThermalControl` task filters them and blinks RED1 every 100 ms. Lab 5 adds a
high-rate diagnostic path for the board's Analog Input trimmer (PA0, DIP
switch A0 must be ON).

```
TIM3 4 kHz ---TRGO--> ADC1 (PA0) --> DMA1 ch1 --> adcBuffer[128], circular
                                                    [ half 0 | half 1 ]
DMA half/full interrupt --> OnDmaEvent (tiny)  --notify-->  DiagProc task
DiagProc: min/max/avg of 64 samples --> prints a D line to the UART itself
```

In this version the processing task does everything after the DMA: it
computes the statistics AND prints them. While it prints, it cannot take the
next block. The `DIAG SLOW` test shows what that costs. Task 4 fixes it with
an SPSC ring buffer and a separate Telemetry task.

## Files

| File | Role |
| --- | --- |
| `Drivers/Tim`, `Drivers/Adc`, `Drivers/Dma` | Drivers: TIM3 sample clock, ADC1 on PA0, DMA1 channel 1 circular |
| `Lib/CycleCounter.c` | DWT cycle counter for timing (replaces a logic analyzer) |
| `src/diag_pipeline.c` | DMA callback, FREE/FILLING/READY/PROCESSING states, processing task |
| `src/diag_polling.c` | Polling variant: a task reads the ADC itself |
| `src/diag_console.c` | D line output, DIAG commands and their replies |
| `src/thermal_task.c`, `runtime/sensor_demo.c` | The Lab 4 system |
| `include/diag_config.h` | All Lab 5 numbers: rate, block size, priorities |

## Variants (CMake option `LAB5_VARIANT`)

| Variant | What it shows |
| --- | --- |
| `pipeline` (default) | The correct ping-pong buffer |
| `ownership_bug` | The callback hands the task the half the DMA is still filling |
| `polling` | A task reads the ADC itself: wrong rate, jitter, starvation (`DIAG SPIN`) |

## Tasks and interrupts

| Priority | Name | Job |
| --- | --- | --- |
| 3 | DiagProc (or DiagPoll) | One block per DMA callback: statistics, then print. Sends command replies too |
| 2 | SensorRx | Parses `SENSOR A B` and `DIAG ...` lines |
| 1 | ThermalControl | Lab 4 state machine, heartbeat on RED1 |
| IRQ 5 | DMA1 channel 1, USART1 RX | Capture and notify only |

## UART (115200 baud, 8N1)

Board to laptop:

- `D,<min>,<max>,<avg>,<rateHz>` for every block (62.5 per second).
- `ACK DIAG ...` or `ERR DIAG ...` after each command.

Laptop to board:

| Command | Effect |
| --- | --- |
| `DIAG ON` / `DIAG OFF` | Start or stop the sample timer (starts ON) |
| `DIAG SLOW <ms>` | Each print takes `<ms>` longer (0 to 50): a slow consumer. Above about 14 the task is slower than the DMA at NORMAL |
| `DIAG SPIN` | Polling variant only: busy-wait sampling for 5 s |
| `SENSOR A B` | Lab 4 thermal input, as before |

## Counters (debugger only: Watches, `diagTrace`)

Nothing below is printed. Add `diagTrace`, `stateTrace` and `stateTraceCount`
to the Watches. Read them at the end of a run, or use a live watch.
Pausing the CPU does not pause the timer, ADC and DMA, so after a pause the
loss counters jump by a few blocks. That is caused by the pause, not a bug.

| Field | Meaning | Correct pipeline at NORMAL |
| --- | --- | --- |
| `blockCount` / `printedBlocks` | Blocks captured / blocks printed | equal or 1 apart |
| `dmaOverruns` | DMA re-entered a half that was not FREE | 0 |
| `discardedBlocks` | Blocks overwritten while PROCESSING (never printed) | 0 |
| `skippedBlocks` | Blocks overwritten while still READY | 0 |
| `ownershipViolations` | Task read a half while the DMA was inside it | 0 |
| `illegalTransitions` | A state change outside FREE, FILLING, READY, PROCESSING | 0 |
| `maxCallbackUs` | Longest DMA callback, in us | far below 450 |
| `maxLatencyUs` | Block READY to task start, in us | about 2000 or less |
| `maxProcessingUs` | Statistics time per block, in us | a few hundred |
| `maxPrintUs` | Time to print one D line (plus DIAG SLOW), in us | about 1800 |
| `measuredRateHz`, `minIntervalUs`, `maxIntervalUs` | Polling variant: measured rate and sample gaps | 0 in the pipeline |

## Memory

`adcBuffer` 256 B + block info and states 26 B. The debugging aids
`diagTrace` and `stateTrace` (384 B) are extra instrumentation, not part of
the data path.
