#pragma once
struct fixsource_t { char *spec; char *server; char *port; char *device; };
static inline void gpsd_source_spec(const char *a, struct fixsource_t *s) { (void)a; (void)s; }
