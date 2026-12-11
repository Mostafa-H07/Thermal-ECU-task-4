/* Task 4 R1: the SPSC ring. See diag_ring.h for the ownership rules.
 *
 * Why the barriers? On this single-core Cortex-M3 the two tasks never run
 * at the same time, but one can preempt the other between any two
 * instructions. What matters is that the stores reach memory in program
 * order. __DMB() makes that explicit (and stops the compiler from moving
 * the slot copy across the volatile head/tail access). On an M3 it costs a
 * cycle or two; on a multi-core or out-of-order CPU it would be essential. */
#include "diag_ring.h"

#include "stm32f1xx.h"   /* __DMB() */

#if defined(LAB5_ORDERING_BUG)
#include "CycleCounter.h"
#include "diag_config.h"
#endif

DiagRing diagRing;

bool Ring_Push(DiagRing *r, const DiagRecord *rec)
{
    uint32_t head = r->head;
    uint32_t tail = r->tail;                 /* Read the other task's counter once. */
    if (head - tail >= RING_SIZE) {          /* Full: drop-newest. */
        r->ovf++;
        return false;
    }
#if defined(LAB5_ORDERING_BUG)
    /* BUG 2 (ordering_bug variant): publish FIRST, fill afterwards. Between
     * the two, the slot still holds the record pushed 16 times ago, and a
     * higher-priority Telemetry that runs now pops exactly that. The busy
     * wait widens the window (see ORDERING_BUG_* in diag_config.h); it
     * spins on the cycle counter so DiagProc never blocks: only a task of
     * higher priority (or an ISR) can get in. */
    r->head = head + 1;                      /* 2. Publish...           (WRONG ORDER) */
    __DMB();
    const uint32_t windowCycles = ORDERING_BUG_WINDOW_US * (SystemCoreClock / 1000000UL);
    const uint32_t windowStart = CycleCounter_Now();
    while ((uint32_t)(CycleCounter_Now() - windowStart) < windowCycles) {
    }
    r->slot[head & RING_MASK] = *rec;        /* 1. ...then fill.        (too late) */
#else
    r->slot[head & RING_MASK] = *rec;        /* 1. Fill the slot... */
    __DMB();                                 /*    ...and make sure it is in memory... */
    r->head = head + 1;                      /* 2. ...before publishing it. If head moved
                                              *    first, Telemetry could preempt us right
                                              *    here and read the slot's OLD record. */
#endif
    uint32_t occ = head + 1 - tail;          /* tail may have moved since: occ is an
                                              * upper bound, fine for a high-water mark. */
    if (occ > r->hw) {
        r->hw = occ;
    }
    return true;
}

bool Ring_Pop(DiagRing *r, DiagRecord *out)
{
    uint32_t tail = r->tail;
    uint32_t head = r->head;                 /* Read the other task's counter once. */
    if (head == tail) {
        return false;                        /* Empty. */
    }
    __DMB();                                 /* Read head before the slot it publishes. */
    *out = r->slot[tail & RING_MASK];        /* 1. Copy the record out... */
    __DMB();                                 /*    ...completely... */
    r->tail = tail + 1;                      /* 2. ...then free the slot. If tail moved
                                              *    first, DiagProc could overwrite the slot
                                              *    while we are still copying it. */
    return true;
}
