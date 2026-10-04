/*
  (C)2026 MultiTech Systems

Description:
    Host test of lgw_dedup_across_batches -- no concentrator needed.

    The shape that earned it, measured on a bench SX1303 (2026-10-04): one
    uplink demodulated twice, tmst 3396024834 and 3396024835, the same channel,
    fetched by two lgw_receive calls and so sent as two PUSH_DATA datagrams.
    merge_packets() never saw both; the network server scored the second copy
    as a repeated FCnt. About 1 uplink in 150 on that gateway.

    Exit status 0 when every case holds.

License: Revised BSD License, see LICENSE.TXT file include in the project
*/


/* -------------------------------------------------------------------------- */
/* --- DEPENDANCIES --------------------------------------------------------- */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "loragw_dedup.h"

/* -------------------------------------------------------------------------- */
/* --- PRIVATE --------------------------------------------------------------- */

static int failures = 0;

#define CHECK(cond, what) do { \
    if (!(cond)) { printf("FAIL: %s (%s:%d)\n", what, __FILE__, __LINE__); failures++; } \
    else { printf("ok:   %s\n", what); } \
} while (0)

static struct lgw_pkt_rx_s pkt(uint32_t tmst, uint8_t chain, uint8_t tag, uint8_t status) {
    struct lgw_pkt_rx_s p;
    memset(&p, 0, sizeof p);
    p.count_us = tmst;
    p.if_chain = chain;
    p.datarate = 10;
    p.status = status;
    p.size = 12;
    memset(p.payload, 0x40, p.size);
    p.payload[11] = tag;
    return p;
}

/* -------------------------------------------------------------------------- */
/* --- MAIN ------------------------------------------------------------------ */

int main(void) {
    lgw_dedup_history_t h;
    struct lgw_pkt_rx_s b[4];
    uint8_t n;

    /* The bench shape: the copy arrives in the next batch, 1 us later. */
    lgw_dedup_reset(&h);
    b[0] = pkt(3396024834u, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "first copy is returned");
    b[0] = pkt(3396024835u, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 0, "next batch's copy 1 us later is dropped");
    CHECK(h.dropped == 1, "the drop is counted");

    /* The window edge is merge_packets()'s: 24 us is a copy, 25 is not. */
    lgw_dedup_reset(&h);
    b[0] = pkt(1000, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(1024, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 0, "24 us apart: a copy");
    lgw_dedup_reset(&h);
    b[0] = pkt(1000, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(1025, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "25 us apart: not a copy");

    /* Not copies: another frame, a retransmission, another channel, rate. */
    lgw_dedup_reset(&h);
    b[0] = pkt(5000, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(5001, 1, 0xB, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "another payload at the same instant is kept");
    b[0] = pkt(1005000, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "the same payload a second later (a retransmission) is kept");
    lgw_dedup_reset(&h);
    b[0] = pkt(7000, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(7001, 2, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "another IF chain is kept (merge_packets' test, and fwd_best_pkt's case)");
    lgw_dedup_reset(&h);
    b[0] = pkt(8000, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(8001, 1, 0xA, STAT_CRC_OK); b[0].datarate = 9;
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "another datarate is kept");

    /* CRC: never drop the only good copy. */
    lgw_dedup_reset(&h);
    b[0] = pkt(9000, 1, 0xA, STAT_CRC_BAD); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(9001, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 1, "a good copy after a CRC-failed one is kept");
    b[0] = pkt(9002, 1, 0xA, STAT_CRC_BAD);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 0, "a CRC-failed copy after a good one is dropped");

    /* The counter wraps every 71.6 minutes; a copy straddling it is a copy. */
    lgw_dedup_reset(&h);
    b[0] = pkt(0xFFFFFFFEu, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(0x00000005u, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 1) == 0, "a copy across the counter wrap is dropped");

    /* Order is kept; only the copy leaves. The copy is FIRST, so a removal
       that swaps the last packet into its slot (merge_packets' remove_pkt)
       would visibly reorder the rest. */
    lgw_dedup_reset(&h);
    b[0] = pkt(20000, 1, 0xA, STAT_CRC_OK); lgw_dedup_across_batches(&h, b, 1);
    b[0] = pkt(20001, 1, 0xA, STAT_CRC_OK);
    b[1] = pkt(21000, 3, 0xC, STAT_CRC_OK);
    b[2] = pkt(22000, 4, 0xD, STAT_CRC_OK);
    n = lgw_dedup_across_batches(&h, b, 3);
    CHECK(n == 2 && b[0].payload[11] == 0xC && b[1].payload[11] == 0xD, "the rest keep their order");

    /* A batch is not compared with itself: that is merge_packets()'s job. */
    lgw_dedup_reset(&h);
    b[0] = pkt(30000, 1, 0xA, STAT_CRC_OK);
    b[1] = pkt(30001, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(&h, b, 2) == 2, "two copies in ONE batch are left to merge_packets");

    /* NULL history: the batch is untouched. */
    b[0] = pkt(40000, 1, 0xA, STAT_CRC_OK);
    CHECK(lgw_dedup_across_batches(NULL, b, 1) == 1, "no history, no change");

    printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}

/* --- EOF ------------------------------------------------------------------ */
