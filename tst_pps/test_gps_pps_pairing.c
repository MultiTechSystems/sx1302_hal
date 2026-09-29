/* A PPS-latched count is paired with the whole second the PPS marks.
 *
 * Replays 400 s of PPS edges into lgw_gps_sync, with the time the receiver
 * reports carrying a synthetic clock bias: a ramp of -10.9 us/s reset by
 * +1 ms whenever it reaches -0.5 ms (the sawtooth measured on a gateway's
 * forwarder log). After each sync, a GPS-timed transmit 3.5 s ahead is
 * converted with lgw_gps2cnt and compared with the exact count for that
 * instant. The concentrator counter runs exactly on GPS time (it tracks the
 * PPS to -0.4 ppm on the real board).
 *
 *   ./test_gps_pps_pairing          -> max error, and "PASS" when <= 2 us
 *
 * Built by hand against libloragw/src/loragw_gps.c with a stub for the one
 * sx1302 call the sync path makes, and header stubs for gpsd (tst_pps/stub):
 *
 *   cc -std=gnu99 -O1 -Wall -Wextra -Itst_pps/stub -Ilibloragw/inc \
 *      tst_pps/test_gps_pps_pairing.c libloragw/src/loragw_gps.c -lm -o tst_pps/t
 *
 * Against the unpatched loragw_gps.c it reports max_error_us=499.0 and FAIL:
 * the sawtooth, carried into the transmit instant.
 *
 * WHAT THE REAL RECEIVER DOES (an MTCDT + MTAC-003 gateway, traced
 * 2026-09-29): the utc handed to the sync is NMEA time and already a whole
 * second; only gps_time (UBX NAV-TIMEGPS) carries the bias -- -354 us,
 * ramping ~+9.9 us/s in the trace. So the slope check (cnt_diff/utc_diff)
 * is clean and the unpatched sync takes its normal path; the bias lives in
 * ref.gps and reaches every GPS-timed transmit. This replay biases utc as
 * well, which is harsher than that receiver and makes the unpatched code
 * take the three-aberrant reset every PPS -- a property of the replay, not
 * a finding about the gateway. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "loragw_gps.h"

int sx1302_gps_enable(bool enable) { (void)enable; return 0; }
bool lgw_board_supports_gps(void) { return true; }

int main(void)
{
    struct tref ref = { 0 };
    const long long gps0 = 1400000000LL;          /* whole GPS seconds */
    const uint32_t count0 = 1000000u;
    double bias_s = 0.0004;                        /* +0.4 ms, sawtooth start */
    double worst_us = 0.0;
    int synced = 0, refused = 0;
    for (int k = 0; k < 400; k++) {
        const uint32_t trig = count0 + (uint32_t)k * 1000000u;
        const double reported = (double)(gps0 + k) + bias_s;   /* epoch time */
        struct timespec gps = { (time_t)floor(reported),
                                (long)((reported - floor(reported)) * 1e9) };
        struct timespec utc = gps;                  /* same clock, same bias */
        if (lgw_gps_sync(&ref, trig, trig + 20000u, utc, gps) == LGW_GPS_SUCCESS) {
            synced++;
        } else {
            refused++;
        }
        bias_s -= 10.9e-6;
        if (bias_s < -0.0005) { bias_s += 0.001; }
        if (ref.systime == 0 || k < 3) { continue; }
        /* A transmit at GPS second gps0+k+3, +0.5 s: its exact count. */
        const struct timespec tx = { (time_t)(gps0 + k + 3), 500000000L };
        uint32_t cnt = 0u;
        if (lgw_gps2cnt(ref, tx, &cnt) != LGW_GPS_SUCCESS) { continue; }
        const double exact = (double)count0 + (double)(k + 3) * 1e6 + 500000.0;
        const double err = fabs((double)cnt - exact);
        if (err > worst_us) { worst_us = err; }
    }
    printf("synced=%d refused=%d max_error_us=%.1f\n", synced, refused, worst_us);
    if (worst_us <= 2.0 && synced > 300) { printf("PASS\n"); return 0; }
    printf("FAIL\n");
    return 1;
}
