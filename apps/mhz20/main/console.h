/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The lab console of the 20 MHz example (app_main.c) and its attach (attach20.c). */
#ifndef MHZ20_CONSOLE_H_
#define MHZ20_CONSOLE_H_

#include <stdarg.h>

#include "lab_shell.h"

/* fmt, then a line end; through sdr_console (IDF's stdio path drops lines). */
void con_print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void con_vprint(const char *fmt, va_list ap);
/* The LTE code's output hook (the trace callback of lte_ue.h). */
void con_lte_out(void *arg, int level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

/* app_main.c: the build stamp (commit and dirty-diff hash). */
extern const char mhz20_build_stamp[];

/* The console's commands (lab_shell_run). */
extern const struct lab_shell mhz20_shell;

/* attach20.c: n attach attempts on the 20 MHz cell; gain: the TX gain step; window_ms: one attempt's time. */
void a20_attach(unsigned attempts, int gain, unsigned window_ms);

#endif /* MHZ20_CONSOLE_H_ */
