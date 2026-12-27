#ifndef FGL_IDLE_RUN_H
#define FGL_IDLE_RUN_H

#include <stdint.h>

#define IDLE_MAX_PINS	16
#define IDLE_MAX_ITEMS	12

/* A waiting loop, as fgl_idle_replay() wants it. */
struct idle_loop {
	uint32_t n;			/* instructions in one pass; 0: nothing known */
	uint32_t pc;
	uint32_t mask[2];		/* which words of 256 bytes its code is in */
	unsigned int nb_pins, nb_items;
	struct idle_pin {		/* must still have this value */
		uint32_t *at, val;
	} pins[IDLE_MAX_PINS];
	struct idle_item {		/* one pass: *at = a * *from + b */
		uint32_t *at, *from, a, b, prev;
	} items[IDLE_MAX_ITEMS];
};

int32_t fgl_idle_replay(struct idle_loop *l, uint32_t budget);

/* If the code at pc is a loop that can only wait for an interrupt, do as many whole
 * passes of it as fit in budget instructions, on gpr[32] and the 2 MiB at ram.
 * Returns the number of instructions that took; 0 if nothing was done. If it is such
 * a loop, *is_loop is 1 and *jr is the PC that a "jr" in it goes to (0: none).
 * keep, if not NULL, gets what fgl_idle_replay() needs to do it again. */
uint32_t fgl_idle_try(uint32_t pc, uint32_t *gpr, uint8_t *ram, uint32_t budget,
		      int *is_loop, uint32_t *jr,
		      struct idle_loop *keep);

/* The same, but it only looks at code that slices keep starting in. */
uint32_t fgl_idle_run(uint32_t pc, uint32_t *gpr, uint8_t *ram, uint32_t budget,
		      uint32_t *jr);

#endif
