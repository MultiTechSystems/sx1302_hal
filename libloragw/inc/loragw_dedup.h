/*
  (C)2026 MultiTech Systems

Description:
    De-duplication of received packets ACROSS lgw_receive batches

License: Revised BSD License, see LICENSE.TXT file include in the project
*/


#ifndef _LORAGW_DEDUP_H
#define _LORAGW_DEDUP_H

/* -------------------------------------------------------------------------- */
/* --- DEPENDANCIES --------------------------------------------------------- */

#include <stdint.h>     /* C99 types */

#include "loragw_hal.h"

/* -------------------------------------------------------------------------- */
/* --- PUBLIC CONSTANTS ----------------------------------------------------- */

/* Packets remembered from earlier batches. A double demodulation lands its
   second copy in the very next batch, microseconds after the first; 16 covers
   a full batch of the previous call with room to spare. */
#define LGW_DEDUP_HISTORY   16

/* -------------------------------------------------------------------------- */
/* --- PUBLIC TYPES --------------------------------------------------------- */

typedef struct {
    struct lgw_pkt_rx_s pkt[LGW_DEDUP_HISTORY];
    uint8_t  next;      /* ring slot the next remembered packet goes into */
    uint8_t  count;     /* slots in use */
    uint32_t dropped;   /* packets dropped as copies of an earlier batch's */
} lgw_dedup_history_t;

/* -------------------------------------------------------------------------- */
/* --- PUBLIC FUNCTIONS PROTOTYPES ------------------------------------------ */

/**
@brief Forget every remembered packet (and the drop count)
@param h history to reset
*/
void lgw_dedup_reset(lgw_dedup_history_t * h);

/**
@brief Remove from a batch the packets an EARLIER batch already returned

The SX1302 can demodulate one transmission twice -- two demodulators, the same
channel, timestamps a microsecond apart -- and the second copy may be fetched
by the next lgw_receive call. merge_packets() de-duplicates within one batch
only, so that copy reached the packet forwarder, which sent it on as a
second uplink with the same FCnt.

A packet is a copy of a remembered one under merge_packets()'s own test
(count_us within 24 us, same IF chain, datarate, size and payload). The first
copy has already been returned, so the later one is the one dropped -- unless
the remembered copy failed its CRC and this one passed: the forwarder drops
a CRC-failed frame, so dropping the good copy would lose the uplink.

Order of the remaining packets is preserved. The packets kept are remembered
for the next call; a batch is not compared against itself.

@param h history kept between calls
@param p batch of packets, compacted in place
@param nb_pkt number of packets in the batch
@return number of packets left in the batch
*/
uint8_t lgw_dedup_across_batches(lgw_dedup_history_t * h, struct lgw_pkt_rx_s * p, uint8_t nb_pkt);

#endif

/* --- EOF ------------------------------------------------------------------ */
