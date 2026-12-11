# Task 4: Diagnostic Stream — Report

STM32F103 (Panda board, 8 MHz HSE) + FreeRTOS. Firmware: `stm32f1-rtos-lab5-student/stm32f1-rtos-lab5-student/`, laptop tool: `linux_diag_tool_lab/linux_diag_tool_lab/`. All measured numbers come from the run outputs in `stm32f1-rtos-lab5-student/stm32f1-rtos-lab5-student/Readings/` (`normal`, `burst`, `pause`, `slow` from the `pipeline` build; `ordering_normal` from the `ordering_bug` build), each as the diag_tool console output (`.txt`) and the D-line log (`.csv`).

Explanation video: TODO

## 1. Design overview

```
TIM3 (4 kHz / 8 kHz) --TRGO--> ADC1 --> DMA1 ch1, circular, 128 samples = 2 halves of 64
                                          | half / full interrupt
                                          v
                         OnDmaEvent (ISR, max 115 us): seq, READY timestamp, half states
                                          | vTaskNotifyGiveFromISR
                                          v
                         DiagProc (prio 3): min / max / avg -> DiagRecord -> Ring_Push
                                          |
                                 SPSC ring, 16 records (diagRing)
                                          |
                         Telemetry (prio 2, every 5 ms): Ring_Pop -> D line, S line, ACK/ERR
                                          |
                                 USART1 115200 baud --> laptop (diag_tool, WSL)
```

The ping-pong half states (FREE → FILLING → READY → PROCESSING → FREE), the DMA callback and the drivers are unchanged from the lab. DiagProc no longer prints; Telemetry is the only task that writes to the UART (D lines, the S line and the command replies queued by SensorRx).

**Record.** One ring entry is 16 bytes (`include/diag_ring.h`):

```c
typedef struct {
    uint32_t seq;          /* block sequence number from the DMA callback (1, 2, 3, ...) */
    uint32_t readyCycles;  /* DWT CYCCNT when the block became READY (in the callback)  */
    DiagSummary s;         /* min, max, avg, rateHz: 4 x uint16_t                        */
} DiagRecord;

typedef struct {
    DiagRecord slot[RING_SIZE];   /* RING_SIZE = 16, RING_MASK = 15                 */
    volatile uint32_t head;       /* writer: DiagProc only                          */
    volatile uint32_t tail;       /* writer: Telemetry only                         */
    uint32_t hw;                  /* writer: DiagProc (highest occupancy)           */
    uint32_t ovf;                 /* writer: DiagProc (records dropped, ring full)  */
} DiagRing;
```

`head` and `tail` are free-running counters. The slot index is `counter & RING_MASK` and the occupancy is `head - tail`; unsigned arithmetic keeps both correct across the 2^32 wrap, and all 16 slots are usable (no "one empty slot" rule).

**Push and pop** (`src/diag_ring.c`, pipeline build):

```c
bool Ring_Push(DiagRing *r, const DiagRecord *rec) {
    uint32_t head = r->head;
    uint32_t tail = r->tail;                    /* read the other task's counter once */
    if (head - tail >= RING_SIZE) { r->ovf++; return false; }   /* full: drop-newest */
    r->slot[head & RING_MASK] = *rec;           /* 1. fill                            */
    __DMB();
    r->head = head + 1;                         /* 2. publish                         */
    uint32_t occ = head + 1 - tail;
    if (occ > r->hw) r->hw = occ;
    return true;
}

bool Ring_Pop(DiagRing *r, DiagRecord *out) {
    uint32_t tail = r->tail;
    uint32_t head = r->head;
    if (head == tail) return false;             /* empty                              */
    __DMB();
    *out = r->slot[tail & RING_MASK];           /* 1. copy out                        */
    __DMB();
    r->tail = tail + 1;                         /* 2. then free the slot              */
    return true;
}
```

No lock is needed because every variable has exactly one writer, and a slot is only written while it lies outside `[tail, head)`. Correctness then rests on two ordering rules:

- **Producer: fill, then publish.** The record must be complete in the slot before `head` makes it visible. If `head` moved first, Telemetry could preempt DiagProc in between and read the slot's old contents (this is the `ordering_bug` variant, section 6).
- **Consumer: copy, then free.** The record must be copied out before `tail` gives the slot back. If `tail` moved first, DiagProc could overwrite the slot while Telemetry is still copying it.

**Why `__DMB()` although `head` and `tail` are volatile.** `volatile` only keeps the volatile accesses themselves in program order. The slots are not volatile, so the compiler may legally move the slot copy after the store to `head` (or after the store to `tail` in Pop), which is exactly the forbidden order. CMSIS defines `__DMB()` as `__ASM volatile ("dmb 0xF":::"memory")`. The `"memory"` clobber is a compiler barrier that pins the slot copy on its side of the counter store, and the `dmb` instruction makes the hardware complete all earlier memory accesses before later ones. On this single-core, cache-less Cortex-M3 the hardware part costs a few cycles and changes little in practice. On a CPU with a write buffer, a cache or a second core it is essential, and making it explicit keeps the code correct if it is ported.

**Why `seq` is the callback's block number.** `seq` is assigned in the DMA callback (`seq = ++diagTrace.blockCount`) for every completed half, before anything can be lost, and DiagProc copies it into the record (no separate push counter). A block lost at any stage therefore leaves a gap in the numbers Telemetry and the laptop see:

- `skip`: the DMA came back to a half that was still READY, so DiagProc never took it,
- `disc`: the DMA overwrote a half while DiagProc was processing it,
- `ovf`: the ring was full and Ring_Push dropped the record.

`readyCycles` is the CYCCNT value at the start of the same callback, so `ageUs = (now - readyCycles) / 8` (8 cycles per µs), taken right before the D line is sent, is the full READY-to-sent latency.

## 2. R2: Telemetry priority

| Task | Priority | Role |
| --- | --- | --- |
| DiagProc | `tskIDLE_PRIORITY + 3` | takes each READY half, statistics, Ring_Push |
| Telemetry | `tskIDLE_PRIORITY + 2` | Ring_Pop, D lines, S line, ACK/ERR replies |
| SensorRx | `tskIDLE_PRIORITY + 2` | UART RX lines: `SENSOR A B`, `DIAG ...` |
| ThermalControl | `tskIDLE_PRIORITY + 1` | Lab 4 control loop, heartbeat LED |

Telemetry runs **below DiagProc** because DiagProc has the hard deadline: it must take each READY half before the DMA comes back to it, within one block period (16 ms at 4 kHz, 8 ms at BURST), or the block is lost (`skip`/`disc`). Telemetry has no such deadline: it can fall behind, because the ring holds the backlog (up to 16 records = 256 ms at 4 kHz). It must not be able to delay DiagProc, and its output is slow and busy-waits (about 87 µs per byte: about 2.8 ms per 32-byte D line, about 15.7 ms per 180-byte S line). Telemetry runs **above ThermalControl** so that the stream keeps flowing while the Lab 4 control loop works; that loop has slack. At the same level as SensorRx, time slicing shares the CPU between the two serial tasks.

Telemetry wakes every **5 ms** with `vTaskDelayUntil` (`DIAG_TELEMETRY_PERIOD_MS`). That is faster than records arrive (one every 16 ms, or 8 ms in BURST), so at steady state the ring holds at most one or two records. Each wake it (1) sends the queued replies, (2) drains the ring unless a PAUSE is active, and (3) sends the S line once per second (`(int32_t)(now - next) >= 0`, wrap-safe).

**Deviation: the drain is capped at 16 records per wake.** With `DIAG SLOW 20` every D line takes over 20 ms while a record arrives every 16 ms, so the ring never empties. An unlimited `while (Ring_Pop(...))` loop would never return, and the S lines and the ACK/ERR replies would stop. With the cap, a wake drains at most one ring's worth (worst case 16 × 23 ms ≈ 0.37 s at SLOW 20) and then sends replies and the S line. In normal operation the cap is never reached.

## 3. R3: overflow policy, drop-newest

When DiagProc pushes into a full ring, the new record is discarded and `ovf` is incremented (`Ring_Push` returns false; DiagProc never waits).

Pros:

- Simple: one comparison, no extra state.
- Lock-free and wait-free for both sides: no critical section, no added interrupt latency.
- The single-writer rule holds: only DiagProc writes `head`, `hw` and `ovf`; only Telemetry writes `tail`.
- Nothing is ever torn: a slot Telemetry may be reading is never written.
- The loss is easy to account for: one dropped record = one `ovf` = one gap in `seq` (pause: `miss` 46 = `ovf` 46).

Cons:

- During an overload the newest data is lost. The records that survive are the oldest ones, so after the stall they are stale: in the PAUSE 1000 run the oldest kept record was sent 991,854 µs after its block became READY (19 records above 32 ms). For a live display this is the wrong half to keep.
- The gap is one contiguous hole (in the pause run, the 46 records after the 16 that were kept), so the most recent state is unknown for as long as the overload lasts.

Alternative considered, drop-oldest: on a full ring the producer would advance `tail` itself to free the oldest slot. That breaks the single-writer rule (`tail` would have two writers), and DiagProc could free the slot Telemetry is copying at that moment, which tears the record. It can be done correctly with a short critical section around Telemetry's copy and DiagProc's overwrite, or with a seqlock (a per-slot version counter that the reader checks before and after the copy, retrying on change). Both cost lock-freedom: the critical section adds interrupt latency to every pop, and the seqlock adds retries and more state. For this lab, where every loss only has to be counted and explained, drop-newest is the better trade.

## 4. Measurements

Laptop clock check: WSL `time sleep 60` against a phone stopwatch showed no visible difference (under ~0.5 s, so under 1 %), so laptop-side rates are trusted.

Sources: **[B]** board, a counter from the S line, timed by the DWT cycle counter, exact. **[L]** laptop, counted by diag_tool with the laptop clock. The `ageUs` values in the CSV are board-timed; the median over them is computed by the tool [L].

| Quantity | How to measure | Normal (64 s) | Burst (10 s at 8 kHz) | Pause 1000 | Slow 20 (~5 s) |
| --- | --- | --- | --- | --- | --- |
| Sustained throughput | records/s received × D line length [L] | 62.5 rec/s, 2034 B/s (D line 32.5 B) | 125 rec/s, 4031 B/s during the burst; run average 93.8 rec/s, 3026 B/s over 20 s | 57.9 rec/s, 1838 B/s over 10 s; 1 rec/s in the paused second, 78 rec/s (2475 B/s) while the backlog drains | 40–41 rec/s while SLOW 20 is on; run average 54.8 rec/s, 1773 B/s over 12 s |
| Burst backlog (largest occupancy) | `hw` during and after [B] | 1 / 1 | 3 (reached in the first second of the burst) / 3 | 16 (first S line after PAUSE, `occ` 16) / 16 | 16 (first S line after SLOW, `occ` 16) / 16 |
| End-to-end latency | `age`: maximum [B], median [L] | max 14,688 µs, median 2,874 µs | max 19,118 µs, median 2,749 µs | max 991,854 µs, median 2,874 µs (19 records > 32 ms) | max 427,799 µs, median 3,852 µs (225 records > 32 ms) |
| Jitter | `gapmax − gapmin` of the DMA callback gap [B] | 16079 − 15921 = 158 µs | 8078 − 7921 = 157 µs at 8 kHz (back at 4 kHz: 16071 − 15928 = 143 µs) | 16012 − 15987 = 25 µs | 16047 − 15952 = 95 µs |
| High-water level | `hw` at the end of the run, of 16 [B] | 1 | 3 | 16 | 16 |
| Losses | `ovf`, `miss`, `disc`, `skip` [B]; laptop missing [L] | none moved (all +0; laptop missing 0, repeated 0) | none moved (all +0; laptop missing 0) | `ovf` +46, `miss` +46, `disc`/`skip` 0: ring full while Telemetry did not read; laptop missing 46 | `ovf` +93, `miss` +93, `disc`/`skip` 0: Telemetry slower than the producer; laptop missing 93 |

Acceptance results (diag_tool): normal PASS (missing 0, repeated 0, max age 14,688 µs < 32 ms, `hw` 1 < 12, measured rate 4001 Hz), burst PASS (laptop missing 0 = board ovf + disc + skip = 0), pause PASS (missing 46 = ovf 46), slow PASS (missing 93 = ovf 93 + disc 0 + skip 0). The board's own measured rate `meas` was 4000 Hz at NORMAL and 8000–8001 Hz in the burst. Exactly 1250 D lines in `burst.csv` carry `rateHz` 8000, i.e. the 10 s burst.

Other board values from the last S lines: longest DMA callback `cb` = 115 µs. READY-to-start latency `lat` and processing time `proc`, at most 584 µs and 1,124 µs (normal) and 575 µs and 1,122 µs (burst), are far inside the 16 ms / 8 ms deadline.

Notes:

- **Normal: max age 14.7 ms, `hw` 1.** The tail of the age distribution comes from the S line. At 180 bytes it occupies the UART for about 15.7 ms, during which Telemetry does not drain. A record that becomes READY just after the S line starts waits up to about 15 ms (`age` 12,968–14,688 µs in the S lines), while the median stays at 2.9 ms (mostly the wait for Telemetry's next 5 ms wake-up, which averages 2.5 ms). Because the S line is shorter than one 16 ms block, at most one record is waiting at a time, so `hw` stays 1.
- **Burst: max age 19.1 ms, `hw` 3.** At 8 ms per block, 2–3 records pile up while an S line (plus the D line in progress) is sent, hence `hw` 3 and the 19 ms maximum. Neither moves any loss counter.
- The jitter rows use the `gapmin/gapmax` of the last S line of each run. The firmware resets them on every rate change, so the burst column shows the 8 kHz values of the last S line inside the burst. The normal run is the longest (64 s), which explains its larger spread compared with the 10 s pause run.

## 5. Questions

**(1) How long can Telemetry stop before the ring overflows?** From an (almost) empty ring, 16 records fit, so the limit is 16 × block period: **256 ms at NORMAL** (16 × 16 ms) and **128 ms at BURST** (16 × 8 ms).

Checked with `DIAG PAUSE 1000` at NORMAL: the first S line during the pause shows `occ` 16, `hw` 16, `ovf` 36 (`prod` 250, `cons` 198). After the pause `ovf` stops at 46, and Telemetry and the laptop both count `miss` = 46 = `ovf`. That is about 62 blocks in 1 s (1000 / 16 = 62.5) minus the 16 the ring held. The BURST limit was not measured with a pause during a burst: TODO.

**(2) Smallest ring size that still passes normal and burst.** The observed `hw` was 1 in normal and 3 in burst, so a ring of 3 slots would have passed both tests (4 to keep power-of-two masking with `& RING_MASK`). 16 is a reasonable choice: it absorbs a consumer stall of about 256 ms at 4 kHz (128 ms at 8 kHz) for only 256 bytes of RAM (16 × 16 bytes), it leaves margin for things the tests do not exercise (a burst of command replies, a longer S line), and it keeps the index masking cheap.

**(3) Why the ring does not save you with `DIAG SLOW 20`.** SLOW 20 is a sustained rate mismatch, not a stall. Telemetry needs more than 20 ms per record (20 ms delay + about 2.8 ms for the D line; the laptop saw 40–41 rec/s while it was on), while a record arrives every 16 ms (62.5 rec/s). The ring fills within the first second (`hw` 16, `occ` 16) and then overflows continuously, about 21 records/s, until SLOW 0: `ovf` 93 = `miss` 93 at the end.

The loss moved compared with the lab version. In the lab, DiagProc printed each block itself, so a 20 ms print made it miss the next half and the DMA overwrote a READY half: the losses appeared as `skip` (lab run counters not in these readings: TODO). Now DiagProc keeps up (`skip` 0, `disc` 0, `lat` at most 516 µs), and all losses are `ovf` in the ring. A ring absorbs temporary stalls (the 1 s pause lost only 62.5 − 16 records); it cannot fix a consumer that is slower on average. That needs a faster consumer, a faster link or less data per second.

## 6. The ordering bug

**What the variant does** (`LAB5_VARIANT=ordering_bug`, define `LAB5_ORDERING_BUG`):

- `Ring_Push` publishes first (`head = head + 1`) and writes the slot afterwards.
- Between the two it busy-waits `ORDERING_BUG_WINDOW_US` = 1000 µs on the cycle counter. This is not `vTaskDelay`: DiagProc keeps the CPU, so only a higher-priority task (or an ISR) can get in.
- Telemetry runs at `ORDERING_BUG_TELEMETRY_PRIORITY` = `tskIDLE_PRIORITY + 4`, above DiagProc.

These are the defaults, i.e. stage 3 of the experiment.

**What the run showed** (`ordering_normal`, 64 s at 4 kHz):

- `dup` and `miss` rise together on the board: +850 dup and +851 miss over 64 S lines, about 13 per second, i.e. one block in five. That fits a 1 ms window landing under one of Telemetry's 5 ms wake-ups.
- `ovf`, `disc`, `skip` and `own` stay 0, and the test fails on missing, repeated and stale.
- The laptop counted 863 repeated and 879 missing. The extra 16 missing come from the first record it received being one of the stale ones (seq 3434, then 3451).
- Every hit has the same shape, one dup plus one miss:

```
D,3454,...,<age ~2 ms>      last good record
D,3439,...,256874           expected 3455; got the slot's record from 16 pushes earlier
D,3456,...                  3455 is never read -> 1 missing
```

All 863 backward records are 15 below the last seq received (831 cases) or 14 below it (32 cases). The record read is always the one left in that slot 16 pushes earlier. Its age is 256,873–261,878 µs, about 16 × 16 ms = 256 ms plus the time to send it, and every one of them is counted stale.

**Explanation.** DiagProc moves `head` and is preempted inside the window by the higher-priority Telemetry, which wakes on its tick. Telemetry sees `head != tail` and pops the slot, but the slot still holds the record written there 16 pushes earlier, so it sends an old `seq`: a dup. When DiagProc resumes it writes the real record into the slot, but `tail` has already moved past it, so that record is never read: a miss. The two tasks never run at the same time; preemption inside the publish-then-fill gap is enough.

**Why it was hidden.** With the normal priorities, Telemetry (2) is below DiagProc (3) and cannot preempt it at all; it only runs once DiagProc blocks, by which time the slot is filled. Even with Telemetry above DiagProc the gap is only a few instructions (~1 µs) and a 1 ms tick almost never lands in it. To make it show we raised Telemetry above DiagProc and widened the gap with the busy-wait. A `vTaskDelay` would not work: DiagProc would block, any task (including Telemetry at a lower priority) could run, and the experiment would no longer isolate preemption by a higher-priority task.

**Stages 1 and 2:** no stage run files are in the readings, so these are not measured (TODO); expected behavior:

| Stage | Window | Telemetry priority | Expected |
| --- | --- | --- | --- |
| 1 | 0 | normal (2) | no dup: nothing can preempt DiagProc in the gap |
| 2 | 0 | above DiagProc (4) | about 0: the gap is ~1 µs |
| 3 | 1000 µs | above DiagProc (4) | many, each one dup + one miss (measured: +850 dup / +851 miss in 64 s) |

**Side effect, and why R2 puts Telemetry below DiagProc.** With Telemetry above DiagProc, Telemetry's long busy-waiting UART sends can hold DiagProc off. In `ordering_normal` the board's READY-to-start latency `lat` reached 15,276 µs, against 584 µs in the pipeline build, just under the 16 ms deadline at NORMAL. At BURST the deadline is 8 ms, so the same delays are expected to make DiagProc miss halves (`disc`, `skip`, `dmaovr` rising). There is no `ordering_burst` run in the readings, so that effect is not measured here (TODO: run `burst` on the `ordering_bug` build and record `disc`, `skip`, `dmaovr`). This is exactly why the pipeline build gives the hard-deadline task the higher priority.
