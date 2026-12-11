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

DiagRing diagRing;

bool Ring_Push(DiagRing *r, const DiagRecord *rec)
{
    uint32_t head = r->head;
    uint32_t tail = r->tail;                 /* Read the other task's counter once. */
    if (head - tail >= RING_SIZE) {          /* Full: drop-newest. */
        r->ovf++;
        return false;
    }
    r->slot[head & RING_MASK] = *rec;        /* 1. Fill the slot... */
    __DMB();                                 /*    ...and make sure it is in memory... */
    r->head = head + 1;                      /* 2. ...before publishing it. If head moved
                                              *    first, Telemetry could preempt us right
                                              *    here and read the slot's OLD record. */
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
