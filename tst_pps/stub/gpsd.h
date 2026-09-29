/* Test stub: only what loragw_gps.c names, so the sync arithmetic can be
 * built without gpsd. Nothing here is exercised by the pairing test. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <time.h>
struct gps_data_t { int gps_fd; };
#define WATCH_ENABLE 0x1
#define WATCH_JSON   0x2
#define WATCH_NMEA   0x4
#define WATCH_RAW    0x8
#define WATCH_DEVICE 0x10
static inline int gps_open(const char *s, const char *p, struct gps_data_t *d) { (void)s; (void)p; (void)d; return -1; }
static inline int gps_stream(struct gps_data_t *d, unsigned f, void *x) { (void)d; (void)f; (void)x; return 0; }
static inline int gps_close(struct gps_data_t *d) { (void)d; return 0; }
static inline bool nanowait(int fd, long ns) { (void)fd; (void)ns; return false; }
#define NS_IN_SEC 1000000000L
