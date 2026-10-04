/*
  (C)2026 MultiTech Systems

Description:
    De-duplication of received packets ACROSS lgw_receive batches

License: Revised BSD License, see LICENSE.TXT file include in the project
*/


/* -------------------------------------------------------------------------- */
/* --- DEPENDANCIES --------------------------------------------------------- */

#include <stdint.h>     /* C99 types */
#include <stdbool.h>    /* bool type */
#include <string.h>     /* memcmp, memcpy, memset */

#include "loragw_dedup.h"

/* -------------------------------------------------------------------------- */
/* --- PRIVATE FUNCTIONS DEFINITION ----------------------------------------- */

/* merge_packets()'s criteria (loragw_hal.c is_same_pkt), with the counter
   difference taken modulo 2^32 so a copy straddling the wrap still matches. */
static bool is_copy(const struct lgw_pkt_rx_s * a, const struct lgw_pkt_rx_s * b) {
    int32_t delta = (int32_t)(a->count_us - b->count_us);

    return (delta >= -24) && (delta <= 24) &&
           (a->if_chain == b->if_chain) &&
           (a->datarate == b->datarate) &&
           (a->size == b->size) &&
           (memcmp(a->payload, b->payload, a->size) == 0);
}

/* ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ */

static void remember(lgw_dedup_history_t * h, const struct lgw_pkt_rx_s * p) {
    memcpy(&h->pkt[h->next], p, sizeof h->pkt[0]);
    h->next = (uint8_t)((h->next + 1) % LGW_DEDUP_HISTORY);
    if (h->count < LGW_DEDUP_HISTORY) {
        h->count += 1;
    }
}

/* -------------------------------------------------------------------------- */
/* --- PUBLIC FUNCTIONS DEFINITION ------------------------------------------ */

void lgw_dedup_reset(lgw_dedup_history_t * h) {
    memset(h, 0, sizeof *h);
}

/* ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ */

uint8_t lgw_dedup_across_batches(lgw_dedup_history_t * h, struct lgw_pkt_rx_s * p, uint8_t nb_pkt) {
    uint8_t kept = 0;
    uint8_t i, j;

    if ((h == NULL) || (p == NULL)) {
        return nb_pkt;
    }

    /* Against the history as it stood BEFORE this batch: a batch is never
       compared with itself, which is merge_packets()'s job and policy. */
    for (i = 0; i < nb_pkt; i++) {
        bool copy = false;
        for (j = 0; j < h->count; j++) {
            const struct lgw_pkt_rx_s * seen = &h->pkt[j];
            if (is_copy(&p[i], seen) &&
                !((seen->status != STAT_CRC_OK) && (p[i].status == STAT_CRC_OK))) {
                copy = true;
                break;
            }
        }
        if (copy) {
            h->dropped += 1;
            continue;
        }
        if (kept != i) {
            memcpy(&p[kept], &p[i], sizeof p[0]);
        }
        kept += 1;
    }

    for (i = 0; i < kept; i++) {
        remember(h, &p[i]);
    }

    return kept;
}

/* --- EOF ------------------------------------------------------------------ */
