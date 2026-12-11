# Task 4: Diagnostic Stream (STM32F103 + FreeRTOS)

Lab 5 firmware turned into a diagnostic stream: the processing task (DiagProc)
no longer prints. It pushes one record per 64-sample block into a lock-free
SPSC ring (16 records), and a Telemetry task drains the ring and is the only
task that writes to the UART. A laptop tool reads the stream, checks it and
logs it.

```
TIM3 --> ADC1 --> DMA ping-pong --> callback --notify--> DiagProc (producer)
                                                            |
                                                   SPSC ring (16 records)
                                                            |
                                                  Telemetry (consumer) --> UART --> laptop
```

Explanation video: https://drive.google.com/file/d/1lu-RTF18cq48ZP1skFRX_Ur_JUyLfygu/view?usp=sharing

## Contents

| Folder | What it is |
| --- | --- |
| `stm32f1-rtos-lab5-student/stm32f1-rtos-lab5-student/` | Firmware (CMake, arm-none-eabi-gcc, FreeRTOS, OpenOCD). Ring: `include/diag_ring.h`, `src/diag_ring.c`; Telemetry task: `src/telemetry.c`; acquisition: `src/diag_pipeline.c`; output format and DIAG commands: `src/diag_console.c`. |
| `linux_diag_tool_lab/linux_diag_tool_lab/` | Laptop tool `diag_tool` (C, Linux/WSL): sends `SENSOR` and `DIAG` commands, parses `D` and `S` lines, checks sequence numbers and ages, logs to `diag_log.csv`, runs the scripted acceptance tests, and can replay a saved log with `--replay`. |
| `report/` | `Task4_report.pdf` (hand-in report) and its source `Task4_report.md`. |
| `stm32f1-rtos-lab5-student/stm32f1-rtos-lab5-student/Readings/` | Logs of the real runs: `normal.csv`, `burst.csv`, `pause.csv`, `slow.csv` (acceptance tests), `ordering_normal.csv` (ordering_bug build), and the tool's console output for each run (`.txt`). |

Serial format (115200 baud, lines end with `\r\n`):

```
D,<seq>,<min>,<max>,<avg>,<rateHz>,<ageUs>
S <variant> clk=<HSE|HSI> rate= prod= cons= occ= hw= ovf= dmaovr= disc= skip= own= miss= dup= age= cb= lat= proc= meas= gapmin= gapmax=
```

## Firmware: build and flash

Needs CMake >= 3.30, Ninja, the Arm GNU toolchain (arm-none-eabi) and OpenOCD.
Tool paths are per machine: put them in a `CMakeUserPresets.json` (not committed)
next to `CMakePresets.json`, for example:

```json
{
  "version": 5,
  "configurePresets": [
    {
      "name": "local-debug",
      "inherits": "debug",
      "binaryDir": "${sourceDir}/cmake-build-local-debug",
      "cacheVariables": {
        "ARM_DIR": "<path to arm-gnu-toolchain-...-arm-none-eabi>",
        "OPENOCD_BIN_DIR": "<path to xpack-openocd-.../bin>"
      }
    }
  ]
}
```

```bash
cd stm32f1-rtos-lab5-student/stm32f1-rtos-lab5-student
cmake --preset local-debug                      # LAB5_VARIANT=pipeline (default)
cmake --build cmake-build-local-debug
cmake --build cmake-build-local-debug --target flash
```

Variants (CMake cache variable `LAB5_VARIANT`): `pipeline`, `ownership_bug`,
`ordering_bug`, `polling`. Use one build folder per variant, for example
`cmake --preset local-debug -B cmake-build-ordering-bug -DLAB5_VARIANT=ordering_bug`.

Commands on the serial port: `DIAG ON`, `DIAG OFF`, `DIAG SLOW <ms>`,
`DIAG PAUSE <ms>`, `DIAG BURST`.

## Laptop tool: build and run (Linux / WSL)

```bash
cd linux_diag_tool_lab/linux_diag_tool_lab
cmake -S . -B build -DCMAKE_C_COMPILER=gcc
cmake --build build
./build/diag_tool /dev/ttyUSB0                       # interactive: type DIAG commands
./build/diag_tool /dev/ttyUSB0 normal normal.csv     # scripted tests: normal, burst, pause, slow
./build/diag_tool --replay samples/replay_sample.txt # no board needed
```

Reset the board before each scripted test (the board counters are totals since reset).

See `linux_diag_tool_lab/linux_diag_tool_lab/README.md` for all options.
