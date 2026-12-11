#ifndef DIAG_RING_H
#define DIAG_RING_H

/* Task 4 R1: lock-free single-producer single-consumer ring of 16 records.
 *
 *   DiagProc (producer) --Ring_Push--> [ 16 slots ] --Ring_Pop--> Telemetry
 *
 * head and tail are free-running counters (they never wrap at 16, only at
 * 2^32). The slot index is counter & RING_MASK, occupancy is head - tail.
 * Unsigned subtraction keeps both right across the 2^32 wrap, and needs no
 * "one empty slot" trick: all 16 slots can be used.
 *
 * No lock is needed because every variable has exactly one writer:
 * head, hw and ovf are written only by DiagProc, tail only by Telemetry,
 * and a slot is written only while it is outside [tail, head), so it is
 * never in Telemetry's hands. The only rule is the ORDER of the writes:
 * a record must be complete before head makes it visible, and it must be
 * copied out before tail gives its slot back. */

#include <stdbool.h>
#include <stdint.h>

#include "diag_types.h"

/* One ring entry (16 bytes). */
typedef struct {
    uint32_t seq;          /* Block sequence number from the DMA callback (1, 2, 3, ...). */
    uint32_t readyCycles;  /* CYCCNT when the block became READY (in the DMA callback). */
    DiagSummary s;         /* min / max / avg / rateHz of the 64 samples. */
} DiagRecord;

#define RING_SIZE 16u                 /* Must be a power of two. */
#define RING_MASK (RING_SIZE - 1u)

typedef struct {
    DiagRecord slot[RING_SIZE];
    volatile uint32_t head;   /* Records published so far.      [DiagProc only] */
    volatile uint32_t tail;   /* Records consumed so far.       [Telemetry only] */
    uint32_t hw;              /* Highest occupancy seen (of 16). [DiagProc] */
    uint32_t ovf;             /* Records dropped: ring full.     [DiagProc] */
} DiagRing;

extern DiagRing diagRing;     /* Global so it is visible in the debugger. */

/* Producer side (DiagProc only). Never waits: if the ring is full the NEW
 * record is dropped and counted in ovf (R3 policy: drop-newest). */
bool Ring_Push(DiagRing *r, const DiagRecord *rec);

/* Consumer side (Telemetry only). False if the ring is empty. */
bool Ring_Pop(DiagRing *r, DiagRecord *out);

#endif
