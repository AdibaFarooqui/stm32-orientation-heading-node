#ifndef TELEMETRY_H
#define TELEMETRY_H
/* Startup only, before runtime logging begins. Not a concurrent logger. */
void dbg_printf(const char *fmt, ...);
#endif
