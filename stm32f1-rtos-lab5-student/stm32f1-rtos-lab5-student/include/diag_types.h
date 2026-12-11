#ifndef DIAG_TYPES_H
#define DIAG_TYPES_H

#include <stdint.h>

/* One processed block: the statistics of 64 samples (8 bytes).
 * Raw samples never leave the MCU; only these summaries do.
 * Task 4 wraps it in a DiagRecord (seq, timestamp): see diag_ring.h. */
typedef struct {
    uint16_t min;          /* 12-bit ADC counts, 0..4095. */
    uint16_t max;
    uint16_t avg;
    uint16_t rateHz;       /* Sample rate the block was taken at. */
} DiagSummary;

/* Ownership of one ping-pong half. */
typedef enum {
    HALF_FREE,        /* Nobody uses it; the DMA may take it next.      */
    HALF_FILLING,     /* Owned by the DMA: being written right now.     */
    HALF_READY,       /* Complete; waiting for the processing task.     */
    HALF_PROCESSING   /* Owned by the processing task.                  */
} HalfState;

#endif
