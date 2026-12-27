/* A WAITING LOOP, N TIMES ROUND AT ONCE.
 *
 * A game that has finished its frame early sits in a loop until an interrupt
 * sets a flag.  When nothing in the loop writes anything, lightrec's idle
 * detection already waits it out.  Many games stir a random seed or count
 * something while they wait, often through a call, and those have to spin: the
 * number of passes is visible in memory afterwards.
 *
 * It can still be worked out.  Nothing else runs inside a time slice, so if the
 * loop's branches and addresses don't depend on anything the loop changes, each
 * pass does the same thing, and when that thing is "x = a * x + b" on each word
 * and register it touches, n passes are one a * x + b too.  fgl_idle_run() is
 * called at the start of a slice.  It follows one pass from pc, and if all of
 * that can be shown, does as many whole passes as fit in the slice.  Memory,
 * registers and the clock end up exactly as if the loop had run.
 *
 * Following a pass costs as much as running a hundred.  So a loop that is entered
 * through the block table gets a door there (lightrec_backend.c), which keeps what
 * was found: the values the pass depends on, and what it does to the rest.  While
 * those values are the same, fgl_idle_replay() only has to do the sums.
 *
 * Anything it doesn't understand (hardware access, GTE, partial stores,
 * multiplies, code outside RAM) means 0: run the loop normally. */

#include <stdint.h>
#include <string.h>

#include "idle_run.h"

#define MAX_OPS		64	/* instructions in one pass */
#define MAX_WORDS	8	/* different memory words it touches */
#define NB		(32 + MAX_WORDS)

/* a * x[src] + b, where x[] is the state at the top of the pass; val is what
 * that is this time round. */
struct aff {
	uint32_t a, b, val;
	int src;
};

struct pass {
	struct aff e[NB];		/* registers, then memory words */
	uint32_t init[NB];
	uint32_t code[MAX_OPS];		/* where its instructions are */
	uint32_t addr[MAX_WORDS];
	int nb_words;
	uint64_t fixed;			/* must not change from pass to pass */
	uint32_t jr;			/* where a "jr" in it went, or 0 */
};

static struct aff aff_const(uint32_t val)
{
	return (struct aff){ .a = 0, .b = val, .val = val, .src = 0 };
}

/* Use the value itself: only good if every pass sees the same one. */
static uint32_t pin(struct pass *p, const struct aff *v)
{
	if (v->a)
		p->fixed |= 1ull << v->src;
	return v->val;
}

static struct aff aff_add(struct pass *p, struct aff x, struct aff y, int sub)
{
	if (sub) {
		y.a = -y.a;
		y.b = -y.b;
		y.val = -y.val;
	}
	if (x.a && y.a && x.src != y.src)
		return aff_const(pin(p, &x) + pin(p, &y));
	if (!x.a)
		x.src = y.src;
	x.a += y.a;
	x.b += y.b;
	x.val += y.val;
	return x;
}

static int find_word(struct pass *p, const uint8_t *ram, uint32_t addr)
{
	int i;

	if ((addr & 0x1fffffff) >= 0x200000 || (addr >> 29 && addr >> 29 != 4 && addr >> 29 != 5))
		return -1;
	addr &= 0x1ffffc;

	for (i = 0; i < p->nb_words; i++)
		if (p->addr[i] == addr)
			return 32 + i;
	if (i == MAX_WORDS)
		return -1;

	p->addr[i] = addr;
	p->nb_words++;
	memcpy(&p->init[32 + i], ram + addr, 4);
	p->e[32 + i] = (struct aff){ .a = 1, .val = p->init[32 + i], .src = 32 + i };
	return 32 + i;
}

/* Follow one pass from pc back to pc.  Returns its length, 0 if it isn't one. */
static unsigned int follow(struct pass *p, const uint8_t *ram, uint32_t start)
{
	uint32_t *code = p->code, pc = start, npc = start + 4, op, imm, x, y;
	unsigned int n, i, rs, rt, rd, sh, loaded = 0;
	uint32_t stored = 0;
	struct aff v;
	int w;

	for (n = 0; n < MAX_OPS; ) {
		uint32_t at = pc & 0x1fffffff, next = npc + 4;
		unsigned int prev = loaded;

		/* Not the kernel's page either: its entry points may be hooked */
		if (at < 0x10000 || at >= 0x200000 || (pc & 3))
			return 0;
		memcpy(&op, ram + at, 4);
		code[n++] = at;

		rs = op >> 21 & 31;
		rt = op >> 16 & 31;
		rd = op >> 11 & 31;
		sh = op >> 6 & 31;
		imm = (uint32_t)(int32_t)(int16_t)op;
		loaded = 0;

		/* Reading a register right after its load gets the old value */
		if (prev && op >> 27 != 1 && (rs == prev || rt == prev))
			return 0;

		switch (op >> 26) {
		case 0x00:
			switch (op & 63) {
			case 0x00: /* sll */
				v = p->e[rt];
				v.a <<= sh;
				v.b <<= sh;
				v.val <<= sh;
				break;
			case 0x02: v = aff_const(pin(p, &p->e[rt]) >> sh); break;
			case 0x03: v = aff_const((int32_t)pin(p, &p->e[rt]) >> sh); break;
			case 0x08: /* jr */
				next = p->jr = pin(p, &p->e[rs]);
				rd = 0;
				break;
			case 0x21: v = aff_add(p, p->e[rs], p->e[rt], 0); break;
			case 0x23: v = aff_add(p, p->e[rs], p->e[rt], 1); break;
			case 0x25: /* or, also "move" */
				if (!rt) {
					v = p->e[rs];
					break;
				}
				if (!rs) {
					v = p->e[rt];
					break;
				} /* fallthrough */
			case 0x24:
			case 0x26:
			case 0x27:
			case 0x2a:
			case 0x2b:
				x = pin(p, &p->e[rs]);
				y = pin(p, &p->e[rt]);
				switch (op & 63) {
				case 0x24: x &= y; break;
				case 0x25: x |= y; break;
				case 0x26: x ^= y; break;
				case 0x27: x = ~(x | y); break;
				case 0x2a: x = (int32_t)x < (int32_t)y; break;
				default: x = x < y; break;
				}
				v = aff_const(x);
				break;
			default:
				return 0;
			}
			if (rd)
				p->e[rd] = v;
			break;
		case 0x01: /* bltz, bgez */
			if (rt > 1)
				return 0;
			if (((int32_t)pin(p, &p->e[rs]) < 0) == !rt)
				next = pc + 4 + (imm << 2);
			break;
		case 0x03: /* jal */
			p->e[31] = aff_const(pc + 8);
			/* fallthrough */
		case 0x02:
			next = ((pc + 4) & 0xf0000000) | (op & 0x3ffffff) << 2;
			break;
		case 0x04: /* beq */
		case 0x05: /* bne */
			if ((pin(p, &p->e[rs]) == pin(p, &p->e[rt])) == (op >> 26 == 4))
				next = pc + 4 + (imm << 2);
			break;
		case 0x06: /* blez */
		case 0x07: /* bgtz */
			if (((int32_t)pin(p, &p->e[rs]) <= 0) == (op >> 26 == 6))
				next = pc + 4 + (imm << 2);
			break;
		case 0x09: /* addiu */
			v = aff_add(p, p->e[rs], aff_const(imm), 0);
			goto set_rt;
		case 0x0a: v = aff_const((int32_t)pin(p, &p->e[rs]) < (int32_t)imm); goto set_rt;
		case 0x0b: v = aff_const(pin(p, &p->e[rs]) < imm); goto set_rt;
		case 0x0c: v = aff_const(pin(p, &p->e[rs]) & (uint16_t)op); goto set_rt;
		case 0x0d: v = aff_const(pin(p, &p->e[rs]) | (uint16_t)op); goto set_rt;
		case 0x0e: v = aff_const(pin(p, &p->e[rs]) ^ (uint16_t)op); goto set_rt;
		case 0x0f: v = aff_const(op << 16); goto set_rt;
		case 0x20: /* lb */
		case 0x21: /* lh */
		case 0x23: /* lw */
		case 0x24: /* lbu */
		case 0x25: /* lhu */
			x = pin(p, &p->e[rs]) + imm;
			i = op >> 26 & 3;	/* bytes to load, less one */
			if ((x & i) || (w = find_word(p, ram, x)) < 0)
				return 0;
			v = p->e[w];
			if (i != 3) {
				y = pin(p, &v) >> (x & 3) * 8;
				switch (op >> 26) {
				case 0x20: y = (int8_t)y; break;
				case 0x21: y = (int16_t)y; break;
				case 0x24: y = (uint8_t)y; break;
				default: y = (uint16_t)y; break;
				}
				v = aff_const(y);
			}
			loaded = rt;
set_rt:
			if (rt)
				p->e[rt] = v;
			break;
		case 0x2b: /* sw */
			x = pin(p, &p->e[rs]) + imm;
			if ((x & 3) || (w = find_word(p, ram, x)) < 0)
				return 0;
			p->e[w] = p->e[rt];
			stored |= 1u << (w - 32);
			break;
		default:
			return 0;
		}

		/* A jump in a delay slot */
		if (npc != pc + 4 && next != npc + 4)
			return 0;

		/* Back at the top, and not by way of a delay slot */
		if (npc == start && next == start + 4) {
			if (loaded)
				return 0;
			break;
		}
		pc = npc;
		npc = next;
	}
	if (npc != start)
		return 0;

	/* It must not write its own code */
	for (w = 0; w < p->nb_words; w++)
		if (stored >> w & 1)
			for (i = 0; i < n; i++)
				if (code[i] == p->addr[w])
					return 0;
	return n;
}

static int is_same(const struct pass *p, int i)
{
	const struct aff *v = &p->e[i];

	return (v->a == 1 && !v->b && v->src == i) || (!v->a && v->b == p->init[i]);
}

/* f after g */
static struct aff after(const struct aff *f, const struct aff *g)
{
	const struct aff *x = &g[f->src];

	return (struct aff){ .a = f->a * x->a, .b = f->a * x->b + f->b, .src = x->src };
}

/* Keep what is known about a pass of n instructions.  Leaves l->n at 0 if it is
 * more than fgl_idle_replay() can do. */
static void remember(struct idle_loop *l, const struct pass *p, uint32_t pc,
		     unsigned int n, uint32_t *gpr, uint8_t *ram)
{
	int item[NB];
	unsigned int i, nb = 32 + p->nb_words;

#define WHERE(i) ((i) < 32 ? &gpr[i] : (uint32_t *)(ram + p->addr[(i) - 32]))

	l->n = 0;
	l->pc = pc;
	l->nb_pins = l->nb_items = 0;
	l->mask[0] = l->mask[1] = 0;

	for (i = 0; i < n; i++)
		l->mask[p->code[i] >> 7 & 1] |= 1u << (p->code[i] >> 2 & 31);

	for (i = 1; i < nb; i++) {
		const struct aff *v = &p->e[i];

		item[i] = -1;
		if (p->fixed >> i & 1) {
			/* The same after each pass, so nothing to write */
			if (l->nb_pins == IDLE_MAX_PINS)
				return;
			l->pins[l->nb_pins].at = WHERE(i);
			l->pins[l->nb_pins++].val = p->init[i];
		} else if (v->a != 1 || v->b || v->src != (int)i) {
			if (l->nb_items == IDLE_MAX_ITEMS)
				return;
			item[i] = l->nb_items++;
		}
	}

	for (i = 1; i < nb; i++) {
		const struct aff *v = &p->e[i], *from = &p->e[v->src];
		struct idle_item *it;

		if (item[i] < 0)
			continue;
		it = &l->items[item[i]];
		it->at = WHERE(i);
		it->a = v->a;
		it->b = v->b;
		if (!v->a)
			it->from = NULL;			/* a constant */
		else if (v->src == (int)i)
			it->from = it->at;			/* made from itself */
		else if (item[v->src] < 0)
			it->from = WHERE(v->src);		/* from what stays */
		else if (!from->a)
			it->from = &l->items[item[v->src]].b;	/* from a constant */
		else if (from->src == v->src)
			it->from = &l->items[item[v->src]].prev;
		else
			return;
	}
#undef WHERE
	l->n = n;
}

/* What fgl_idle_try() does, for a loop it has seen.  -1: it isn't the same any more. */
int32_t fgl_idle_replay(struct idle_loop *l, uint32_t budget)
{
	const struct idle_pin *pin = l->pins, *end = pin + l->nb_pins;
	struct idle_item *it, *last = l->items + l->nb_items;
	uint32_t n = l->n, k, m, a, b, x;

	if (!n)
		return -1;
	if (budget <= 2 * n)
		return 0;

	for (; pin < end; pin++)
		if (*pin->at != pin->val)
			return -1;

	k = (budget - 1) / n;

	/* All but the last pass, for the ones made from themselves: others
	 * want the value from before it. */
	for (it = l->items; it < last; it++) {
		if (it->from != it->at)
			continue;
		x = *it->at;
		a = it->a;
		b = it->b;
		if (a == 1) {
			x += b * (k - 1);
		} else {
			for (m = k - 1; m; m >>= 1) {
				if (m & 1)
					x = a * x + b;
				b += a * b;
				a *= a;
			}
		}
		it->prev = x;
	}

	for (it = l->items; it < last; it++) {
		if (!it->from)
			*it->at = it->b;
		else if (it->from == it->at)
			*it->at = it->a * it->prev + it->b;
		else
			*it->at = it->a * *it->from + it->b;
	}
	return k * n;
}

uint32_t fgl_idle_try(uint32_t pc, uint32_t *gpr, uint8_t *ram, uint32_t budget,
		      int *is_loop, uint32_t *jr, struct idle_loop *keep)
{
	struct aff tot[NB], tmp[NB];
	uint8_t list[NB];
	unsigned int i, j, n, nb = 0, k;
	struct pass p;

	p.nb_words = 0;
	p.fixed = 0;
	p.jr = 0;
	*is_loop = 0;
	if (keep)
		keep->n = 0;
	for (i = 0; i < 32; i++) {
		p.init[i] = i ? gpr[i] : 0;
		p.e[i] = (struct aff){ .a = 1, .val = p.init[i], .src = i };
	}
	p.e[0] = aff_const(0);

	n = follow(&p, ram, pc);
	if (!n)
		return 0;

	for (i = 0; i < 32 + p.nb_words; i++)
		if ((p.fixed >> i & 1) && !is_same(&p, i))
			return 0;
	if (keep)
		remember(keep, &p, pc, n, gpr, ram);

	for (i = 0; i < 32 + p.nb_words; i++) {
		if (is_same(&p, i)) {
			/* May be a constant that others are made from */
			p.e[i] = (struct aff){ .a = 1, .src = i };
			continue;
		}
		list[nb++] = i;
	}

	*is_loop = 1;
	*jr = p.jr;

	/* Leave at least one instruction, so that the slice still ends in the
	 * loop, where it would have. */
	k = (budget - 1) / n;
	if (k < 2)
		return 0;

	for (i = 0; i < 32 + p.nb_words; i++)
		tot[i] = (struct aff){ .a = 1, .src = i };
	for (j = k; ; ) {
		if (j & 1) {
			for (i = 0; i < nb; i++)
				tmp[i] = after(&tot[list[i]], p.e);
			for (i = 0; i < nb; i++)
				tot[list[i]] = tmp[i];
		}
		j >>= 1;
		if (!j)
			break;
		for (i = 0; i < nb; i++)
			tmp[i] = after(&p.e[list[i]], p.e);
		for (i = 0; i < nb; i++)
			p.e[list[i]] = tmp[i];
	}

	for (i = 0; i < nb; i++) {
		const struct aff *v = &tot[list[i]];
		uint32_t val = v->a * p.init[v->src] + v->b;

		if (list[i] < 32)
			gpr[list[i]] = val;
		else
			memcpy(ram + p.addr[list[i] - 32], &val, 4);
	}
	return k * n;
}

/* At the start of a slice. */
uint32_t fgl_idle_run(uint32_t pc, uint32_t *gpr, uint8_t *ram, uint32_t budget,
		      uint32_t *jr)
{
	static uint32_t recent[16], refused[16];
	static unsigned int calls;
	unsigned int slot = (pc >> 2) & 15;
	uint32_t ops;
	int is_loop, seen;

	*jr = 0;

	/* It may have been looked at just as the wait ended: ask again now and then */
	if (!(++calls & 255))
		memset(refused, 0, sizeof(refused));

	/* A loop that waits is met slice after slice, or frame after frame; the
	 * rest of the game shouldn't pay for this. */
	seen = recent[slot] == pc;
	recent[slot] = pc;
	if (!seen || budget < 32 || refused[slot] == pc)
		return 0;

	ops = fgl_idle_try(pc, gpr, ram, budget, &is_loop, jr, NULL);
	if (!is_loop)
		refused[slot] = pc;
	return ops;
}
