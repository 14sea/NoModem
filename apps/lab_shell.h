/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The lab's USB console line editor and its common commands, shared by both apps (lab_shell.c). */
#ifndef LAB_SHELL_H_
#define LAB_SHELL_H_

#include <stdbool.h>
#include <stddef.h>

/* One app's console: `version` prints stamp; `softsim load <n>` takes the next line of n hex characters to
 * sim_install (0: loaded); `softsim status` asks sim_loaded; `softsim clear` prints sim_clear's reply. Other
 * commands go to run (false: not found). */
struct lab_shell {
	const char *stamp;
	int (*sim_install)(const char *hex, size_t len);
	bool (*sim_loaded)(void);
	const char *(*sim_clear)(void);
	bool (*run)(char **w, int n);
};

/* Read a line, run it, print the "lte> " prompt; forever. scripts/load_sim.py relies on the echo, the prompt,
 * Ctrl-C, and "SoftSIM ready" before the hex line. */
void lab_shell_run(const struct lab_shell *app) __attribute__((noreturn));

#endif /* LAB_SHELL_H_ */
