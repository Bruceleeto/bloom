// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPU emulation using the AICA
 *
 * Copyright (C) 2024 Paul Cercueil <paul@crapouillou.net>
 *
 * The AICA plays the 24 voices, with two of its channels for each: one for the
 * left side and one for the right. The ADPCM is decoded once, when the game
 * writes it to the sound RAM, to 16-bit samples in the AICA's RAM, at a place
 * that only depends on the address in the PSX sound RAM.
 *
 * The position and the envelope of each voice are also followed here, in
 * emulated time, as games can read the envelope and ask for an interrupt when
 * a voice reaches a given address.
 *
 * CD audio (XA and CDDA) goes to a ring buffer, played by two more channels.
 * The reverb is a program for the AICA's DSP.
 *
 * The ARM isn't used, it's left in an endless loop. The 2 MiB of the AICA's RAM
 * are used as follows:
 *   0x00000	the ARM's endless loop
 *   0x10000	CD audio, left then right
 *   0x20000	reverb
 *   0x40000	samples
 *
 * Not handled: frequency modulation, volume sweeps, the capture buffers.
 */

#include <arch/timer.h>
#include <dc/g2bus.h>
#include <dc/spu.h>

#include <math.h>
#include <psemu_plugin_defs.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define H_SPUmvolL	0x0d80
#define H_SPUmvolR	0x0d82
#define H_SPUrvolL	0x0d84
#define H_SPUrvolR	0x0d86
#define H_SPUon1	0x0d88
#define H_SPUon2	0x0d8a
#define H_SPUoff1	0x0d8c
#define H_SPUoff2	0x0d8e
#define H_Noise1	0x0d94
#define H_Noise2	0x0d96
#define H_RVBon1	0x0d98
#define H_RVBon2	0x0d9a
#define H_SPUReverbAddr	0x0da2
#define H_SPUirqAddr	0x0da4
#define H_SPUaddr	0x0da6
#define H_SPUdata	0x0da8
#define H_SPUctrl	0x0daa
#define H_SPUstat	0x0dae
#define H_CDLeft	0x0db0
#define H_CDRight	0x0db2
#define H_SPUcmvolL	0x0db8
#define H_Reverb	0x0dc0

#define CTRL_ON		0x8000
#define CTRL_UNMUTE	0x4000
#define CTRL_REVERB	0x0080
#define CTRL_IRQ	0x0040
#define CTRL_CDREVERB	0x0004
#define CTRL_CD		0x0001
#define STAT_IRQ	0x0040

#define NUM_VOICES	24

/* Pairs of AICA channels. There are more than voices, so that a voice can
 * start again on another pair in the same instant its old one is stopped. */
#define NUM_PAIRS	30

/* The two channels for the CD audio */
#define STREAM_CHN	(NUM_PAIRS * 2)

/* A channel that never plays, to write CTRL_KEYEX to. Writing it to another
 * one would also set its key-on bit, which the AICA clears by itself when a
 * sample ends. */
#define KEY_CHN		63

#define CYCLES_PER_SAMPLE 768
#define SAMPLES_PER_FRAME (44100 / 50)

/* How often the volumes are updated while an envelope is moving */
#define UPDATE_SAMPLES	176

#define RAM_SIZE	0x80000
#define BLOCK_SIZE	16
#define BLOCK_SAMPLES	28
#define BLOCK_BYTES	(BLOCK_SAMPLES * 2)
#define NUM_BLOCKS	(RAM_SIZE / BLOCK_SIZE)

/* The capture buffers are at the start of the RAM; no samples there. The
 * space in the AICA's RAM is used for the noise. */
#define FIRST_BLOCK	(0x1000 / BLOCK_SIZE)
#define NOISE_SAMPLES	(FIRST_BLOCK * BLOCK_SAMPLES)

#define BLOCK_END	0x1
#define BLOCK_REPEAT	0x2
#define BLOCK_LOOP	0x4

/* Positions are counted in samples from the start of the RAM, with the
 * fraction in the low 12 bits. */
#define POS_SHIFT	12

/* The AICA's positions are 16-bit */
#define HW_MAX_SAMPLES	0xffff

/* ARM instruction that jumps to itself */
#define ARM_LOOP	0xeafffffe

/* AICA RAM */
#define STREAM_MEM	0x10000
#define REVERB_MEM	0x20000
#define SAMPLES_MEM	0x40000

/* Length of the ring buffer for the CD audio, in samples */
#define STREAM_SAMPLES	0x4000

/* AICA registers */
#define AICA_REGS	0xa0700000
#define AICA_EFFECT_OUT	(AICA_REGS + 0x2000)
#define AICA_DSP_RING	(AICA_REGS + 0x2804)
#define AICA_DSP_COEF	(AICA_REGS + 0x3000)
#define AICA_DSP_ADDR	(AICA_REGS + 0x3200)
#define AICA_DSP_PROG	(AICA_REGS + 0x3400)
#define AICA_MONITOR	(AICA_REGS + 0x280c)
#define AICA_POSITION	(AICA_REGS + 0x2814)
#define CHN_CTRL	0x00
#define CHN_ADDR	0x04
#define CHN_LOOP_START	0x08
#define CHN_LOOP_END	0x0c
#define CHN_ENV1	0x10
#define CHN_ENV2	0x14
#define CHN_PITCH	0x18
#define CHN_LFO		0x1c
#define CHN_DSP		0x20
#define CHN_PAN		0x24
#define CHN_LEVEL	0x28
#define CTRL_KEYEX	0x8000
#define CTRL_KEYON	0x4000
#define CTRL_LOOP	0x0200

/* Volumes are handled as attenuations, 128 steps for a factor of two. That is
 * eight times finer than the AICA's. */
#define ATT_OCTAVE	128
#define ATT_SILENT	0x4000
#define LEVEL_SILENT	0xff
#define LEVEL_UNKNOWN	0x100

enum adsr_state {
	ADSR_ATTACK,
	ADSR_DECAY,
	ADSR_SUSTAIN,
	ADSR_RELEASE,
};

struct adsr {
	enum adsr_state state;
	uint16_t lo, hi;	/* the two registers */
	int vol;
	unsigned int counter;
};

/* What plays from a given block, until the first block with the end flag */
struct segment {
	uint32_t end;		/* in samples */
	uint32_t loop;		/* in samples */
	bool repeat;
};

struct voice {
	/* Emulated state */
	bool running;		/* the position is valid */
	bool audible;
	bool ignore_loop;	/* the game did set the loop address itself */
	uint16_t pitch;
	uint32_t cycles;	/* time of the position and envelope */
	uint32_t pos;
	uint32_t loop_addr;
	struct segment seg;
	struct adsr adsr;
	unsigned int att[2];

	/* What the AICA is doing */
	struct pair *pair;
	bool hw_loop;
	bool hw_restart;
	uint32_t hw_start, hw_loop_start, hw_end;
};

/* Two AICA channels, and what was last written to them */
struct pair {
	uint8_t chn;
	uint8_t draining;	/* frames left before it's stopped */
	uint16_t ctrl;
	uint16_t pitch;
	uint16_t level[2];
	bool reverb;
};

static struct voice voices[NUM_VOICES];
static struct pair pairs[NUM_PAIRS];

/* The free pairs, the one stopped the longest ago first. The last ones, from
 * free_ready, are not stopped yet: that takes a write with CTRL_KEYEX. */
static struct pair *free_pairs[NUM_PAIRS];
static unsigned int free_count, free_ready;

static uint8_t spu_ram[RAM_SIZE] __attribute__((aligned(32)));
static uint16_t spu_regs[0x200];
static uint32_t end_flags[NUM_BLOCKS / 32], loop_flags[NUM_BLOCKS / 32];

static uint16_t spu_ctrl, spu_stat;
static uint32_t spu_addr, irq_addr;
static uint32_t noise_mask, reverb_mask;
static unsigned int master_att[2];

/* Blocks written through the data register, but not decoded yet */
static unsigned int dirty_first, dirty_end;

/* The last two samples decoded, and the block that follows */
static int hist_1, hist_2;
static unsigned int hist_block;

static uint32_t time_cycles, dma_end_cycles, keyon_cycles, event_cycles;
static bool dma_active, event_pending;
static unsigned int capture_pos;

static uint8_t att_lut[64];

static void (*cdda_cb)(short, short);
static void (*irq_cb)(int);
static void (*schedule_cb)(unsigned int);

static inline unsigned int min_u(unsigned int a, unsigned int b)
{
	return a < b ? a : b;
}

static inline uint32_t sample_to_aica(uint32_t sample)
{
	return SAMPLES_MEM + sample * 2;
}

static unsigned int attenuation(unsigned int vol, unsigned int bits)
{
	unsigned int msb;

	if (!vol)
		return ATT_SILENT;

	msb = 31 - __builtin_clz(vol);

	return (bits - 1 - msb) * ATT_OCTAVE
		+ att_lut[((vol << 6) >> msb) & 0x3f];
}

/* Interrupts */

static bool irq_enabled(void)
{
	return (spu_ctrl & (CTRL_ON | CTRL_IRQ)) == (CTRL_ON | CTRL_IRQ);
}

static void do_irq(int cycles_after)
{
	if (irq_enabled() && !(spu_stat & STAT_IRQ)) {
		spu_stat |= STAT_IRQ;
		if (irq_cb)
			irq_cb(cycles_after);
	}
}

/* Ask for SPUasync() to be called after a number of samples */
static void schedule(uint32_t cycles, unsigned int samples)
{
	uint32_t when = cycles + samples * CYCLES_PER_SAMPLE;

	if (event_pending && (int32_t)(when - event_cycles) >= 0)
		return;

	event_pending = true;
	event_cycles = when;

	if (schedule_cb)
		schedule_cb(samples * CYCLES_PER_SAMPLE);
}

/* Envelopes */

/* The next change of the envelope: what is added, and every how many samples */
struct adsr_rate {
	int step;
	unsigned int shift;
	bool exp;		/* the step is relative to the volume */
};

/* Returns false if the envelope doesn't move */
static bool adsr_get_rate(const struct adsr *adsr, struct adsr_rate *rate)
{
	unsigned int val;
	bool down = true, exp = true;

	/* The rates have four steps for a factor of two, except the ones of
	 * the decay and release which only have one. */
	switch (adsr->state) {
	case ADSR_ATTACK:
		val = (adsr->lo >> 8) & 0x7f;
		exp = adsr->lo & 0x8000;
		down = false;
		if (val == 0x7f)
			return false;
		break;
	case ADSR_DECAY:
		val = ((adsr->lo >> 4) & 0xf) << 2;
		break;
	case ADSR_SUSTAIN:
		val = (adsr->hi >> 6) & 0x7f;
		exp = adsr->hi & 0x8000;
		down = adsr->hi & 0x4000;
		if (val == 0x7f || (down ? !adsr->vol : adsr->vol == 0x7fff))
			return false;
		break;
	default:
		val = (adsr->hi & 0x1f) << 2;
		exp = adsr->hi & 0x20;
		if (val == 0x7c)
			return false;
		break;
	}

	rate->step = 7 - (val & 3);
	if (down)
		rate->step = ~rate->step;

	val >>= 2;
	rate->shift = 0;
	if (val < 11)
		rate->step *= 1 << (11 - val);
	else
		rate->shift = val - 11;

	/* Going up, "exponential" means four times slower near the top */
	if (exp && !down && adsr->vol >= 0x6000)
		rate->shift += 2;
	rate->shift = min_u(rate->shift, 15);
	rate->exp = exp && down;

	return true;
}

/* Advance the envelope. Returns false once the voice has faded out. */
static bool adsr_run(struct adsr *adsr, unsigned int samples)
{
	unsigned int inc, left, nb, max;
	struct adsr_rate rate;
	int vol, limit;

	while (samples) {
		if (adsr->state == ADSR_RELEASE && !adsr->vol)
			return false;
		if (!adsr_get_rate(adsr, &rate))
			break;

		inc = 0x8000 >> rate.shift;
		left = (0x8000 - adsr->counter + inc - 1) >> (15 - rate.shift);

		if (samples < left) {
			adsr->counter += samples * inc;
			break;
		}

		adsr->counter = 0;
		vol = adsr->vol;
		max = 1 + ((samples - left) >> rate.shift);

		if (rate.exp) {
			limit = 1;
			if (adsr->state == ADSR_DECAY)
				limit = ((adsr->lo & 0xf) + 1) << 11;

			for (nb = 0; nb < max; ) {
				vol += (rate.step * vol) >> 15;
				nb++;
				if (vol < limit)
					break;
			}
		} else if (rate.step < 0) {
			nb = min_u(max, (vol - rate.step - 1) / -rate.step);
			vol += (int)nb * rate.step;
		} else {
			limit = vol < 0x6000 ? 0x6000 : 0x7fff;
			nb = min_u(max, (limit - vol + rate.step - 1) / rate.step);
			vol += (int)nb * rate.step;
		}

		samples -= left + ((nb - 1) << rate.shift);

		if (vol < 0)
			vol = 0;
		else if (vol > 0x7fff)
			vol = 0x7fff;
		adsr->vol = vol;

		if (adsr->state == ADSR_ATTACK && vol == 0x7fff)
			adsr->state = ADSR_DECAY;
		else if (adsr->state == ADSR_DECAY
			 && vol < ((adsr->lo & 0xf) + 1) << 11)
			adsr->state = ADSR_SUSTAIN;
	}

	return adsr->state != ADSR_RELEASE || adsr->vol;
}

/* ADPCM */

static void decode_block(int16_t *dst, const uint8_t *src)
{
	static const int8_t f[16][2] = {
		{ 0, 0 }, { 60, 0 }, { 115, -52 }, { 98, -55 }, { 122, -60 },
	};
	unsigned int i, shift = 16 + (src[0] & 0xf);
	int f1 = f[src[0] >> 4][0], f2 = f[src[0] >> 4][1];
	int s1 = hist_1, s2 = hist_2, sample;
	uint32_t bits = 0;

	for (i = 0; i < BLOCK_SAMPLES; i++) {
		if (!(i & 1))
			bits = src[2 + i / 2];

		sample = (int32_t)(bits << 28) >> shift;
		bits >>= 4;

		sample += ((s1 * f1) >> 6) + ((s2 * f2) >> 6);
		if (sample > 32767)
			sample = 32767;
		else if (sample < -32768)
			sample = -32768;

		s2 = s1;
		s1 = sample;
		dst[i] = sample;
	}

	hist_1 = s1;
	hist_2 = s2;
}

/* Get the two samples that come before a block */
static void load_history(unsigned int block)
{
	const struct voice *v;
	unsigned int prev = block - 1;
	uint32_t val;

	/* When a playing voice loops to this block, what comes before is the
	 * end of the loop. Games that stream do that. */
	for (v = voices; v < &voices[NUM_VOICES]; v++) {
		if (v->audible && v->seg.repeat
		    && v->seg.loop == block * BLOCK_SAMPLES) {
			prev = v->seg.end / BLOCK_SAMPLES - 1;
			break;
		}
	}

	if (v == &voices[NUM_VOICES]) {
		if (block == hist_block)
			return;

		if (block == FIRST_BLOCK
		    || (spu_ram[prev * BLOCK_SIZE + 1] & BLOCK_END)) {
			hist_1 = hist_2 = 0;
			return;
		}
	}

	val = g2_read_32(SPU_RAM_UNCACHED_BASE
			 + sample_to_aica(prev * BLOCK_SAMPLES + 26));
	hist_1 = (int16_t)(val >> 16);
	hist_2 = (int16_t)val;
}

static void decode_blocks(unsigned int block, unsigned int end)
{
	static int16_t buf[32 * BLOCK_SAMPLES] __attribute__((aligned(32)));
	unsigned int i, nb;
	uint32_t bit, dst;
	const uint8_t *src;

	if (block < FIRST_BLOCK)
		block = FIRST_BLOCK;
	if (block >= end)
		return;

	load_history(block);

	while (block < end) {
		/* Four blocks are a multiple of 32 bytes. Get aligned to that
		 * first, for the store queues. */
		nb = min_u(end - block, (block & 3) ? 4 - (block & 3) : 32);

		for (i = 0; i < nb; i++) {
			src = &spu_ram[(block + i) * BLOCK_SIZE];
			bit = 1u << ((block + i) & 31);

			decode_block(&buf[i * BLOCK_SAMPLES], src);

			if (src[1] & BLOCK_LOOP)
				loop_flags[(block + i) / 32] |= bit;
			else
				loop_flags[(block + i) / 32] &= ~bit;

			if (src[1] & BLOCK_END) {
				end_flags[(block + i) / 32] |= bit;

				/* The next block starts another sample */
				hist_1 = hist_2 = 0;
			} else {
				end_flags[(block + i) / 32] &= ~bit;
			}
		}

		dst = sample_to_aica(block * BLOCK_SAMPLES);
		if (dst & 31)
			spu_memload(dst, buf, nb * BLOCK_BYTES);
		else
			spu_memload_sq(dst, buf, nb * BLOCK_BYTES);

		block += nb;
	}

	hist_block = end;
}

/* Find the end and the loop point of what plays from a given block */
static void find_segment(struct segment *seg, unsigned int block,
			 uint32_t *loop_addr, bool ignore_loop)
{
	unsigned int word = block / 32, end;
	uint32_t bits = end_flags[word] & (~0u << (block & 31));

	while (!bits && ++word < NUM_BLOCKS / 32)
		bits = end_flags[word];

	if (bits)
		end = word * 32 + __builtin_ctz(bits);
	else
		end = NUM_BLOCKS - 1;

	/* The last loop flag before the end is the one that counts */
	if (!ignore_loop) {
		word = end / 32;
		bits = loop_flags[word] & (~0u >> (31 - (end & 31)));

		while (!bits && word > block / 32)
			bits = loop_flags[--word];

		if (bits) {
			word = word * 32 + 31 - __builtin_clz(bits);
			if (word >= block)
				*loop_addr = word * BLOCK_SIZE;
		}
	}

	seg->end = (end + 1) * BLOCK_SAMPLES;
	seg->loop = *loop_addr / BLOCK_SIZE * BLOCK_SAMPLES;
	seg->repeat = (spu_ram[end * BLOCK_SIZE + 1]
		       & (BLOCK_END | BLOCK_REPEAT))
		== (BLOCK_END | BLOCK_REPEAT);
}

/* AICA channels. Everything here must be called with the G2 bus locked. */

static void aica_write(uintptr_t addr, uint32_t val)
{
	static unsigned int count;

	if (!(count++ & 7))
		g2_fifo_wait();

	g2_write_32_raw(addr, val);
}

static void hw_write(unsigned int chn, unsigned int reg, uint32_t val)
{
	aica_write(AICA_REGS + chn * 0x80 + reg, val);
}

static void pair_write(const struct pair *pair, unsigned int reg, uint32_t val)
{
	hw_write(pair->chn, reg, val);
	hw_write(pair->chn + 1, reg, val);
}

static void pair_write_ctrl(struct pair *pair, uint16_t ctrl)
{
	pair->ctrl = ctrl;
	pair_write(pair, CHN_CTRL, ctrl);
}

/* Start and stop all the channels according to their key-on bit, at once.
 * This has no effect on the ones already started. */
static void hw_key_execute(void)
{
	hw_write(KEY_CHN, CHN_CTRL, CTRL_KEYEX);
	free_ready = free_count;
}

/* The caller must call hw_key_execute() afterwards */
static void pair_free(struct pair *pair)
{
	pair->draining = 0;
	pair_write_ctrl(pair, pair->ctrl & ~CTRL_KEYON);
	free_pairs[free_count++] = pair;
}

static struct pair *pair_alloc(void)
{
	struct pair *pair;
	unsigned int i;

	if (!free_ready) {
		for (i = 0; i < NUM_PAIRS; i++) {
			if (pairs[i].draining)
				pair_free(&pairs[i]);
		}

		/* A channel only starts again if it was seen stopped, and the
		 * AICA looks at it once per sample. */
		hw_key_execute();
		g2_fifo_wait();
		timer_spin_delay_ns(25000);
	}

	pair = free_pairs[0];
	free_count--;
	free_ready--;
	memmove(&free_pairs[0], &free_pairs[1],
		free_count * sizeof(free_pairs[0]));

	return pair;
}

static uint32_t hw_pitch(unsigned int pitch)
{
	unsigned int msb;

	/* The lowest the AICA can do */
	if (pitch < 0x10)
		pitch = 0x10;

	msb = 31 - __builtin_clz(pitch);

	return ((msb - 12) & 0xf) << 11 | (((pitch << 10) >> msb) & 0x3ff);
}

static bool voice_is_noise(const struct voice *v)
{
	return noise_mask & (1u << (v - voices));
}

/* Decide what the AICA has to play for the current segment of a voice */
static void voice_plan(struct voice *v)
{
	struct segment seg = v->seg;
	uint32_t loop_addr = v->loop_addr;
	unsigned int i;

	if (voice_is_noise(v)) {
		v->hw_start = v->hw_loop_start = 0;
		v->hw_end = NOISE_SAMPLES;
		v->hw_loop = true;
		return;
	}

	/* If the "loop" is just the data that follows, play it as one */
	for (i = 0; i < 4 && seg.repeat && seg.loop == seg.end
	     && seg.end < NUM_BLOCKS * BLOCK_SAMPLES; i++)
		find_segment(&seg, seg.end / BLOCK_SAMPLES,
			     &loop_addr, v->ignore_loop);

	v->hw_loop_start = v->hw_start;
	v->hw_end = seg.end;
	v->hw_loop = false;

	if (seg.end - v->hw_start > HW_MAX_SAMPLES) {
		/* voice_continue() will do the rest */
		v->hw_end = v->hw_start + HW_MAX_SAMPLES;
	} else if (seg.repeat && seg.loop >= v->hw_start
		   && seg.loop < seg.end) {
		v->hw_loop_start = seg.loop;
		v->hw_loop = true;
	}
}

/* The data or the loop address changed: update what the AICA plays */
static void voice_replan(struct voice *v)
{
	uint32_t loop_start = v->hw_loop_start, end = v->hw_end;
	bool loop = v->hw_loop;
	g2_ctx_t ctx;

	if (!v->pair || v->hw_restart)
		return;

	voice_plan(v);

	if (loop_start == v->hw_loop_start && end == v->hw_end
	    && loop == v->hw_loop)
		return;

	ctx = g2_lock();
	pair_write(v->pair, CHN_LOOP_START, v->hw_loop_start - v->hw_start);
	pair_write(v->pair, CHN_LOOP_END, v->hw_end - v->hw_start);
	if (loop != v->hw_loop)
		pair_write_ctrl(v->pair, v->pair->ctrl ^ CTRL_LOOP);
	g2_unlock(ctx);
}

/* Attenuation for the AICA, 16 steps for a factor of two */
static unsigned int hw_level(int att)
{
	if (att < 0)
		return 0;

	return min_u((att + ATT_OCTAVE / 32) / (ATT_OCTAVE / 16),
		     LEVEL_SILENT);
}

static unsigned int voice_level(const struct voice *v, int vol,
				unsigned int side)
{
	unsigned int att;

	if (!v->audible || !vol || !v->pitch || !(spu_ctrl & CTRL_UNMUTE))
		return LEVEL_SILENT;

	att = attenuation(vol, 15) + v->att[side] + master_att[side];

	return hw_level(att);
}

static unsigned int voice_hw_pitch(const struct voice *v)
{
	unsigned int clock;

	if (!voice_is_noise(v))
		return v->pitch;

	/* The noise has its own clock, common to all voices */
	clock = (spu_ctrl >> 10) & 0xf;

	return clock < 14 ? 0x1000 >> (14 - clock) : 0x1000;
}

/* Send two channels to the left and right inputs of the reverb, or not */
static void hw_write_reverb(unsigned int chn, bool enable)
{
	hw_write(chn, CHN_DSP, enable ? 0xf0 : 0);
	hw_write(chn + 1, CHN_DSP, enable ? 0xf1 : 0);
}

/* Write the volumes and pitch that changed. */
static void voice_update_hw(struct voice *v)
{
	struct pair *pair = v->pair;
	struct adsr adsr = v->adsr;
	unsigned int i, level, pitch;
	bool reverb;

	/* The volume will be used until the next update. An attack can be
	 * much shorter than that; use where it will be at half-way. */
	if (v->audible && adsr.state == ADSR_ATTACK)
		adsr_run(&adsr, UPDATE_SAMPLES / 2);

	pitch = hw_pitch(voice_hw_pitch(v));
	if (pitch != pair->pitch) {
		pair->pitch = pitch;
		pair_write(pair, CHN_PITCH, pitch);
	}

	for (i = 0; i < 2; i++) {
		level = voice_level(v, adsr.vol, i);
		if (level == pair->level[i])
			continue;

		pair->level[i] = level;

		/* Filter off */
		hw_write(pair->chn + i, CHN_LEVEL, level << 8 | 0x24);
	}

	reverb = (spu_ctrl & CTRL_REVERB)
		&& (reverb_mask & (1u << (v - voices)));
	if (reverb != pair->reverb) {
		pair->reverb = reverb;
		hw_write_reverb(pair->chn, reverb);
	}
}

/* Start voices on the AICA, from hw_start */
static void hw_start_voices(uint32_t mask)
{
	struct pair *old;
	struct voice *v;
	uint32_t addr;
	g2_ctx_t ctx;

	ctx = g2_lock();

	for (v = voices; mask; v++, mask >>= 1) {
		if (!(mask & 1))
			continue;

		voice_plan(v);
		v->hw_restart = false;

		old = v->pair;
		v->pair = pair_alloc();
		voice_update_hw(v);

		addr = sample_to_aica(v->hw_start);
		pair_write(v->pair, CHN_ADDR, addr & 0xffff);
		pair_write(v->pair, CHN_LOOP_START,
			   v->hw_loop_start - v->hw_start);
		pair_write(v->pair, CHN_LOOP_END, v->hw_end - v->hw_start);
		pair_write_ctrl(v->pair, CTRL_KEYON
				| (v->hw_loop ? CTRL_LOOP : 0) | addr >> 16);

		if (old)
			pair_free(old);
	}

	hw_key_execute();

	g2_unlock(ctx);
}

/* Get the position of an AICA channel, in samples from its start */
static uint32_t hw_get_position(unsigned int chn)
{
	uint32_t val;
	g2_ctx_t ctx;

	ctx = g2_lock();
	g2_fifo_wait();
	g2_write_32_raw(AICA_MONITOR, chn << 8);
	g2_fifo_wait();
	/* It's updated once per sample */
	timer_spin_delay_ns(25000);
	val = g2_read_32_raw(AICA_POSITION) & 0xffff;
	g2_unlock(ctx);

	return val;
}

/* The AICA can't play more than 65535 samples in one go. Move the start of
 * the longer ones to where the AICA is, once it has done half of that. */
static void voice_continue(struct voice *v)
{
	uint32_t pos, model = v->pos >> POS_SHIFT;

	if (v->hw_loop || v->hw_end >= v->seg.end
	    || v->hw_end - v->hw_start < HW_MAX_SAMPLES
	    || model < v->hw_start + HW_MAX_SAMPLES / 2)
		return;

	pos = hw_get_position(v->pair->chn);
	pos = pos ? pos + v->hw_start : model;

	/* What it plays until it's started again */
	pos += (v->pitch * 2) >> POS_SHIFT;

	if (pos < v->seg.end) {
		v->hw_start = pos;
		v->hw_restart = true;
	}
}

/* CD audio */

/* A ring buffer that two channels play in a loop. The emulation gives the data
 * at the speed it runs at, and that can be slower than a real PSX. Rather than
 * having holes in the sound, play it slower too. */
static struct {
	bool playing, xa, mixed, silenced;
	unsigned int rate;
	unsigned int write;		/* position in the ring */
	unsigned int fill;		/* last seen, in samples */
	unsigned int target;		/* what it should be after a write */
	int error;			/* average distance to that, times 16 */
	unsigned int pitch, level[2];
	bool reverb;
	uint8_t vol[2][2];		/* from left/right to left/right */
	int att[2];

	/* The store queues write 16 samples at once, the rest waits here */
	int16_t buf[2][256 + 16] __attribute__((aligned(32)));
	unsigned int left;

	/* Emulated and real time of the last frames, for the speed */
	uint32_t last_cycles;
	uint64_t last_ns;
	float cycles, ns;
} stream;

static uint32_t stream_mem(unsigned int side, unsigned int pos)
{
	return STREAM_MEM + (side * STREAM_SAMPLES + pos) * 2;
}

/* Called with the G2 bus locked */
static void stream_update_hw(void)
{
	unsigned int i, level, pitch;
	float speed, ratio;
	bool reverb;

	if (!stream.playing)
		return;

	/* PSX clock: 33.8688 MHz */
	speed = stream.ns > 0.0f
		? stream.cycles * (1000.0f / 33.8688f) / stream.ns : 1.0f;
	if (speed > 0.98f)
		speed = 1.0f;
	else if (speed < 0.25f)
		speed = 0.25f;

	/* Get slowly back to the right fill level */
	ratio = (float)stream.error / (float)(stream.target * 64);
	if (ratio > 0.05f)
		ratio = 0.05f;
	else if (ratio < -0.05f)
		ratio = -0.05f;

	pitch = hw_pitch((unsigned int)((float)stream.rate * (4096.0f / 44100.0f)
					* speed * (1.0f + ratio)));
	if (pitch != stream.pitch) {
		stream.pitch = pitch;
		hw_write(STREAM_CHN, CHN_PITCH, pitch);
		hw_write(STREAM_CHN + 1, CHN_PITCH, pitch);
	}

	for (i = 0; i < 2; i++) {
		level = LEVEL_SILENT;
		if ((spu_ctrl & CTRL_CD) && stream.att[i] < ATT_SILENT / 2)
			level = hw_level(stream.att[i] + (int)master_att[i]);

		if (level != stream.level[i]) {
			stream.level[i] = level;
			hw_write(STREAM_CHN + i, CHN_LEVEL, level << 8 | 0x24);
		}
	}

	reverb = spu_ctrl & CTRL_CDREVERB;
	if (reverb != stream.reverb) {
		stream.reverb = reverb;
		hw_write_reverb(STREAM_CHN, reverb);
	}
}

static void stream_set_volumes(void)
{
	unsigned int i;
	int vol;

	/* The AICA only does the volume of each side. The rest is rare, and
	 * done when the samples are copied. */
	stream.mixed = stream.vol[0][1] || stream.vol[1][0];

	for (i = 0; i < 2; i++) {
		vol = (int16_t)spu_regs[(H_CDLeft - 0xc00) / 2 + i];
		if (vol < 0)
			vol = -vol;

		stream.att[i] = attenuation(vol, 15);
		if (!stream.mixed) {
			/* 0x80 is the full volume, but it goes up to 0xff */
			vol = stream.vol[i][i];
			stream.att[i] += vol ? (int)attenuation(vol, 8) - ATT_OCTAVE
				: ATT_SILENT;
		}
	}
}

static void stream_stop(void)
{
	g2_ctx_t ctx;

	if (!stream.playing)
		return;

	stream.playing = false;

	ctx = g2_lock();
	hw_write(STREAM_CHN, CHN_CTRL, 0);
	hw_write(STREAM_CHN + 1, CHN_CTRL, 0);
	hw_key_execute();
	g2_fifo_wait();
	/* So that it can be started again right away */
	timer_spin_delay_ns(25000);
	g2_unlock(ctx);
}

static void stream_start(void)
{
	unsigned int i, addr;
	g2_ctx_t ctx;

	stream.playing = true;

	ctx = g2_lock();
	stream_update_hw();
	for (i = 0; i < 2; i++) {
		addr = stream_mem(i, 0);
		hw_write(STREAM_CHN + i, CHN_ADDR, addr & 0xffff);
		hw_write(STREAM_CHN + i, CHN_LOOP_START, 0);
		hw_write(STREAM_CHN + i, CHN_LOOP_END, STREAM_SAMPLES);
		hw_write(STREAM_CHN + i, CHN_CTRL,
			 CTRL_KEYON | CTRL_LOOP | addr >> 16);
	}
	hw_key_execute();
	g2_unlock(ctx);
}

/* Update the fill level. Stops if there's nothing left to play. */
static void stream_check(void)
{
	unsigned int fill;

	if (!stream.playing)
		return;

	fill = (stream.write - hw_get_position(STREAM_CHN))
		& (STREAM_SAMPLES - 1);

	/* It only goes down, unless the AICA got past the end */
	if (fill > stream.fill)
		stream_stop();

	stream.fill = fill;
}

static void stream_silence(unsigned int pos, unsigned int nb)
{
	unsigned int i, len = min_u(nb, STREAM_SAMPLES - pos);

	for (i = 0; i < 2; i++) {
		spu_memset_sq(stream_mem(i, pos), 0, len * 2);
		if (len < nb)
			spu_memset_sq(stream_mem(i, 0), 0, (nb - len) * 2);
	}
}

/* Once per frame */
static void stream_frame(uint32_t cycles)
{
	uint64_t now = timer_ns_gettime64();

	/* Averages, over half a second or so */
	stream.cycles += (float)(cycles - stream.last_cycles)
		- stream.cycles * (1.0f / 32.0f);
	stream.ns += (float)(int64_t)(now - stream.last_ns)
		- stream.ns * (1.0f / 32.0f);
	stream.last_cycles = cycles;
	stream.last_ns = now;

	stream_check();

	/* If the data is late or finished, there's old data after it */
	if (stream.playing && !stream.silenced
	    && stream.fill < stream.rate / 20) {
		stream.silenced = true;
		stream_silence(stream.write, (stream.rate / 10) & ~15);
	}
}

static void stream_write_buf(unsigned int nb)
{
	unsigned int i, len = min_u(nb, STREAM_SAMPLES - stream.write);

	for (i = 0; i < 2; i++) {
		spu_memload_sq(stream_mem(i, stream.write), stream.buf[i],
			       len * 2);
		if (len < nb)
			spu_memload_sq(stream_mem(i, 0), &stream.buf[i][len],
				       (nb - len) * 2);
	}

	stream.write = (stream.write + nb) & (STREAM_SAMPLES - 1);
}

static int clamp16(int val)
{
	if (val > 32767)
		return 32767;
	if (val < -32768)
		return -32768;
	return val;
}

static void stream_copy(const int16_t *pcm, unsigned int samples, bool stereo)
{
	unsigned int i, nb, full, step = stereo ? 2 : 1;
	int16_t *left, *right;
	int l, r;

	while (samples) {
		nb = min_u(samples, 256);
		samples -= nb;

		left = &stream.buf[0][stream.left];
		right = &stream.buf[1][stream.left];

		if (stream.mixed) {
			for (i = 0; i < nb; i++, pcm += step) {
				l = pcm[0];
				r = pcm[step - 1];
				left[i] = clamp16((l * stream.vol[0][0]
						   + r * stream.vol[1][0]) >> 7);
				right[i] = clamp16((l * stream.vol[0][1]
						    + r * stream.vol[1][1]) >> 7);
			}
		} else {
			for (i = 0; i < nb; i++, pcm += step) {
				left[i] = pcm[0];
				right[i] = pcm[step - 1];
			}
		}

		nb += stream.left;
		full = nb & ~15;
		stream.left = nb & 15;

		if (full) {
			stream_write_buf(full);
			for (i = 0; i < 2; i++)
				memcpy(stream.buf[i], &stream.buf[i][full],
				       stream.left * 2);
		}
	}
}

static void stream_play(const int16_t *pcm, unsigned int samples,
			unsigned int rate, bool stereo, bool xa)
{
	unsigned int lead;
	bool start;

	if (rate != stream.rate || xa != stream.xa)
		stream_stop();

	stream_check();
	start = !stream.playing;

	if (start) {
		/* Start with some silence, so that the data that follows can
		 * be late */
		lead = (rate / 12) & ~15;
		stream.rate = rate;
		stream.xa = xa;
		stream.write = 0;
		stream.left = 0;
		stream.fill = lead;
		stream.target = lead + samples;
		stream.error = 0;

		stream_silence(0, lead);
		stream.write = lead;
	} else if (stream.fill + samples + 32 > STREAM_SAMPLES) {
		return;
	}

	stream.silenced = false;
	stream_copy(pcm, samples, stereo);
	stream.fill += samples;

	if (start)
		stream_start();
	else
		stream.error += (int)(stream.fill - stream.target)
			- stream.error / 16;
}

static void stream_init(void)
{
	unsigned int i;

	stream.playing = false;
	stream.pitch = 0xffff;
	stream.level[0] = stream.level[1] = LEVEL_UNKNOWN;
	stream.reverb = false;
	stream.cycles = stream.ns = 0.0f;
	stream.last_ns = timer_ns_gettime64();
	stream.last_cycles = 0;
	stream.vol[0][0] = stream.vol[1][1] = 0x80;
	stream.vol[0][1] = stream.vol[1][0] = 0;
	stream_set_volumes();

	for (i = STREAM_CHN; i < STREAM_CHN + 2; i++) {
		hw_write(i, CHN_ENV1, 0x1f);
		hw_write(i, CHN_ENV2, 0x1f);
		hw_write(i, CHN_LFO, 0);
		hw_write(i, CHN_DSP, 0);
		hw_write(i, CHN_PAN, i == STREAM_CHN ? 0xf1f : 0xf0f);
	}
}

/* Reverb */

/*
 * The PSX's reverb, for the AICA's DSP. For each side, the input goes through
 * two filters with a reflection ("same" and "different" side), whose results
 * are read back at four places ("comb"), then through two all-pass filters.
 *
 * The PSX does this at 22050 Hz, the DSP at 44100 Hz, so the delays are twice
 * as long. The DSP runs 128 steps per sample, and each one does:
 *   ACC = X * coefficient + B
 * with X an input, a word read from the RAM or a temporary, and B the last ACC
 * or zero. What a step stores is the result of the step before it. The RAM can
 * only be used from odd steps, and a word read is there three steps later.
 */

enum {
	/* Read, in this order for each side. The index is also the one of the
	 * DSP's input register. */
	RVB_SAME_PREV, RVB_DIFF_PREV, RVB_SAME_REFLECT, RVB_DIFF_REFLECT,
	RVB_COMB1, RVB_COMB2, RVB_COMB3, RVB_COMB4,
	RVB_APF1_READ, RVB_APF2_READ,
	RVB_READS,

	/* Written, after the reads of the two sides */
	RVB_WRITES = RVB_READS * 2,
	RVB_SAME = 0, RVB_DIFF, RVB_APF1, RVB_APF2,
	RVB_NB_WRITES,
	RVB_NB_ADDRS = RVB_WRITES + RVB_NB_WRITES * 2,
};

enum rvb_coef {
	COEF_ZERO, COEF_ONE, COEF_KEEP, COEF_IN_L, COEF_IN_R, COEF_WALL,
	COEF_COMB1, COEF_COMB2, COEF_COMB3, COEF_COMB4,
	COEF_APF1, COEF_APF1_NEG, COEF_APF2, COEF_APF2_NEG,
	COEF_OUT_L, COEF_OUT_R,
	COEF_NB,
};

/* The four 16-bit words of a step */
#define DSP_TEMP_READ(n)	((uint64_t)(n) << 9)
#define DSP_TEMP_WRITE(n)	((uint64_t)(0x100 | (n) << 1))
#define DSP_X_INPUT(n)		((uint64_t)(0x8000 | (n) << 7) << 16)
#define DSP_Y_COEF		((uint64_t)0x2000 << 16)
#define DSP_RAM_LATCH(n)	((uint64_t)(0x40 | (n) << 1) << 16)
#define DSP_RAM_WRITE(n)	((uint64_t)0x4000 << 32 | (uint64_t)(n) << 57)
#define DSP_RAM_READ(n)		((uint64_t)0x2000 << 32 | (uint64_t)(n) << 57)
#define DSP_OUTPUT(n)		((uint64_t)(0x1000 | (n) << 8) << 32)
#define DSP_B_ZERO		((uint64_t)0x2 << 32)
#define DSP_B_ACC		((uint64_t)0x1 << 32)
#define DSP_VOICES(n)		(0x20 + (n))

#define DSP_STEPS		128
#define DSP_RING_WORDS		0x10000
#define DSP_RING_128K		(3 << 13)
/* Zero, in the format used in the RAM */
#define DSP_RAM_ZERO		0x60006000

static uint8_t rvb_coefs[DSP_STEPS];
static bool reverb_changed;

static void reverb_build(uint64_t *prog)
{
	unsigned int i, side, base, wr, n;

	for (i = 0; i < DSP_STEPS; i++) {
		prog[i] = DSP_Y_COEF | DSP_B_ZERO;
		rvb_coefs[i] = COEF_ZERO;
	}

#define STEP(ops, coef) do { \
		prog[n] = (prog[n] & ~DSP_B_ZERO) | (ops); \
		rvb_coefs[n++] = (coef); \
	} while (0)

	for (i = 0; i < RVB_WRITES; i++) {
		prog[1 + i * 2] |= DSP_RAM_READ(i);
		prog[3 + i * 2] |= DSP_RAM_LATCH(i);
	}

	n = 2 + RVB_WRITES * 2;

	/* new = (1 - iir) * previous + iir * (input + wall * reflection) */
	for (i = 0; i < 4; i++) {
		side = i & 1;
		base = side * RVB_READS + i / 2;
		wr = RVB_WRITES + side * RVB_NB_WRITES + i / 2;

		STEP(DSP_X_INPUT(base + RVB_SAME_PREV) | DSP_B_ZERO, COEF_KEEP);
		STEP(DSP_X_INPUT(DSP_VOICES(side)) | DSP_B_ACC, COEF_IN_L + side);
		STEP(DSP_X_INPUT(base + RVB_SAME_REFLECT) | DSP_B_ACC, COEF_WALL);
		STEP(DSP_RAM_WRITE(wr) | DSP_B_ZERO, COEF_ZERO);
	}

	for (side = 0; side < 2; side++) {
		base = side * RVB_READS;
		wr = RVB_WRITES + side * RVB_NB_WRITES;

		for (i = 0; i < 4; i++)
			STEP(DSP_X_INPUT(base + RVB_COMB1 + i)
			     | (i ? DSP_B_ACC : DSP_B_ZERO), COEF_COMB1 + i);

		/* write = in - apf * read; out = write * apf + read */
		STEP(DSP_X_INPUT(base + RVB_APF1_READ) | DSP_B_ACC, COEF_APF1_NEG);
		STEP(DSP_RAM_WRITE(wr + RVB_APF1) | DSP_TEMP_WRITE(0)
		     | DSP_X_INPUT(base + RVB_APF1_READ) | DSP_B_ZERO, COEF_ONE);
		STEP(DSP_B_ACC, COEF_ZERO);
		STEP(DSP_TEMP_READ(0) | DSP_B_ACC, COEF_APF1);

		STEP(DSP_X_INPUT(base + RVB_APF2_READ) | DSP_B_ACC, COEF_APF2_NEG);
		STEP(DSP_RAM_WRITE(wr + RVB_APF2) | DSP_TEMP_WRITE(1)
		     | DSP_X_INPUT(base + RVB_APF2_READ) | DSP_B_ZERO, COEF_ONE);
		STEP(DSP_B_ACC, COEF_ZERO);
		STEP(DSP_TEMP_READ(1) | DSP_B_ACC, COEF_APF2);

		STEP(DSP_TEMP_WRITE(2) | DSP_B_ZERO, COEF_ZERO);
		STEP(DSP_B_ZERO, COEF_ZERO);
		STEP(DSP_TEMP_READ(2) | DSP_B_ZERO, COEF_OUT_L + side);
		STEP(DSP_OUTPUT(side) | DSP_B_ZERO, COEF_ZERO);
	}
#undef STEP
}

static float reverb_reg(unsigned int reg)
{
	return (float)(int16_t)spu_regs[(reg - 0xc00) / 2] * (1.0f / 32768.0f);
}

/* Write the volumes and delays. Called with the G2 bus locked. */
static void reverb_update(void)
{
	/* Registers with the addresses, for the left side. The ones for the
	 * right side follow them. */
	static const uint8_t regs[RVB_READS] = {
		0x14, 0x24, 0x20, 0x30, 0x18, 0x1c, 0x28, 0x2c, 0x34, 0x38,
	};
	static const uint8_t write_regs[RVB_NB_WRITES] = {
		0x14, 0x24, 0x34, 0x38,
	};
	const uint16_t *rvb = &spu_regs[(H_Reverb - 0xc00) / 2];
	uint32_t start = spu_regs[(H_SPUReverbAddr - 0xc00) / 2];
	int offsets[RVB_NB_ADDRS], space, max = 0, val;
	float coefs[COEF_NB] = { 0 }, iir, scale = 2.0f;
	unsigned int i, side;

	reverb_changed = false;

	/* In 16-bit words */
	space = 0x40000 - start * 4;

	for (i = 0; i < RVB_NB_ADDRS; i++) {
		if (i < RVB_WRITES) {
			side = i / RVB_READS;
			val = rvb[regs[i % RVB_READS] / 2 + side];

			if (i % RVB_READS == RVB_APF1_READ)
				val -= rvb[0];
			else if (i % RVB_READS == RVB_APF2_READ)
				val -= rvb[1];
		} else {
			side = (i - RVB_WRITES) / RVB_NB_WRITES;
			val = rvb[write_regs[(i - RVB_WRITES) % RVB_NB_WRITES] / 2
				  + side];
		}

		val = val * 4 % space;
		if (val < 0)
			val += space;
		if (val > max)
			max = val;
		offsets[i] = val;
	}

	/* The longest reverb doesn't fit in the DSP's 64K words. Shorten its
	 * delays then. */
	if (max * 2 >= DSP_RING_WORDS)
		scale = (float)(DSP_RING_WORDS - 1) / (float)max;

	for (i = 0; i < RVB_NB_ADDRS; i++) {
		/* The DSP goes through its RAM backwards */
		val = -(int)((float)offsets[i] * scale);

		/* These are what was written for the last sample */
		if (i < RVB_WRITES && i % RVB_READS <= RVB_DIFF_PREV)
			val++;

		aica_write(AICA_DSP_ADDR + i * 4, val & (DSP_RING_WORDS - 1));
	}

	/* 0 or 1 at the end, when the reverb isn't set up */
	if (start > 0x200 && start != 0xffff) {
		/* The same filter, at the DSP's sample rate */
		iir = reverb_reg(H_Reverb + 0x04);
		if (iir > 0.0f)
			iir = 1.0f - powf(1.0f - iir, 1.0f / scale);

		coefs[COEF_ONE] = 1.0f;
		coefs[COEF_KEEP] = 1.0f - iir;
		coefs[COEF_IN_L] = iir * reverb_reg(H_Reverb + 0x3c);
		coefs[COEF_IN_R] = iir * reverb_reg(H_Reverb + 0x3e);
		coefs[COEF_WALL] = iir * reverb_reg(H_Reverb + 0x0e);
		for (i = 0; i < 4; i++)
			coefs[COEF_COMB1 + i] = reverb_reg(H_Reverb + 0x06 + i * 2);
		coefs[COEF_APF1] = reverb_reg(H_Reverb + 0x10);
		coefs[COEF_APF1_NEG] = -coefs[COEF_APF1];
		coefs[COEF_APF2] = reverb_reg(H_Reverb + 0x12);
		coefs[COEF_APF2_NEG] = -coefs[COEF_APF2];
		coefs[COEF_OUT_L] = reverb_reg(H_SPUrvolL);
		coefs[COEF_OUT_R] = reverb_reg(H_SPUrvolR);
	}

	for (i = 0; i < DSP_STEPS; i++) {
		if (rvb_coefs[i] == COEF_ZERO)
			continue;

		/* 13 bits, in the high ones of the register */
		val = (int)(coefs[rvb_coefs[i]] * 4096.0f);
		if (val > 4095)
			val = 4095;
		else if (val < -4096)
			val = -4096;
		aica_write(AICA_DSP_COEF + i * 4, (val * 8) & 0xffff);
	}
}

static void reverb_init(void)
{
	uint64_t prog[DSP_STEPS];
	unsigned int i, j;
	g2_ctx_t ctx;

	reverb_build(prog);

	/* No output while it's being changed */
	ctx = g2_lock();
	for (i = 0; i < 16; i++)
		aica_write(AICA_EFFECT_OUT + i * 4, 0);
	for (i = 0; i < DSP_STEPS * 4; i++)
		aica_write(AICA_DSP_PROG + i * 4, 0);
	aica_write(AICA_DSP_RING, DSP_RING_128K | REVERB_MEM / 2048);
	g2_unlock(ctx);

	spu_memset_sq(REVERB_MEM, DSP_RAM_ZERO, DSP_RING_WORDS * 2);

	ctx = g2_lock();
	for (i = 0; i < DSP_STEPS; i++) {
		aica_write(AICA_DSP_COEF + i * 4, 0);
		for (j = 0; j < 4; j++)
			aica_write(AICA_DSP_PROG + (i * 4 + j) * 4,
				   (prog[i] >> (j * 16)) & 0xffff);
	}
	reverb_update();
	aica_write(AICA_EFFECT_OUT, 0xf1f);
	aica_write(AICA_EFFECT_OUT + 4, 0xf0f);
	g2_unlock(ctx);
}

/* Voices */

static void voice_find_segment(struct voice *v, unsigned int block)
{
	find_segment(&v->seg, block, &v->loop_addr, v->ignore_loop);
}

static bool irq_in_range(uint32_t from, uint32_t to)
{
	uint32_t pos = (irq_addr / BLOCK_SIZE * BLOCK_SAMPLES) << POS_SHIFT;

	return pos >= from && pos <= to;
}

/* The voice reached the end of its segment and jumps to the loop address.
 * Returns that address. */
static uint32_t voice_loop(struct voice *v)
{
	struct segment old = v->seg;
	uint32_t len;

	if (!old.repeat) {
		/* The AICA stops by itself. It may not be there yet, so let it
		 * finish. */
		if (v->pair) {
			v->pair->draining = 2;
			v->pair = NULL;
		}
		v->audible = false;
		v->hw_restart = false;
		v->adsr.vol = 0;
		v->adsr.state = ADSR_RELEASE;
	}

	v->pos -= old.end << POS_SHIFT;
	voice_find_segment(v, v->loop_addr / BLOCK_SIZE);

	/* Don't go one by one through loops shorter than an update */
	len = (v->seg.end - old.loop) << POS_SHIFT;
	if (v->seg.repeat && v->seg.loop == old.loop && v->pos >= len) {
		v->pos %= len;
		if (irq_in_range(old.loop << POS_SHIFT,
				 (v->seg.end << POS_SHIFT) - 1))
			do_irq(0);
	}

	v->pos += old.loop << POS_SHIFT;

	if (!v->audible || voice_is_noise(v))
		return old.loop << POS_SHIFT;

	if (old.loop == old.end && v->hw_end > old.end) {
		/* Just the data that follows; the AICA went on with it */
		voice_replan(v);
	} else if (!v->hw_loop || v->hw_loop_start != old.loop
		   || v->hw_end != old.end) {
		/* Not something that the AICA can do by itself */
		v->hw_start = min_u(v->pos >> POS_SHIFT, v->seg.end - 1);
		v->hw_restart = true;
	}

	return old.loop << POS_SHIFT;
}

/* Bring a voice up to date */
static void voice_sync(struct voice *v, uint32_t cycles)
{
	int32_t diff = cycles - v->cycles;
	unsigned int samples, nb;
	uint32_t from;
	bool irq = irq_enabled();

	if (!v->running || diff < CYCLES_PER_SAMPLE)
		return;

	samples = (uint32_t)diff / CYCLES_PER_SAMPLE;
	v->cycles += samples * CYCLES_PER_SAMPLE;

	if (v->audible && !adsr_run(&v->adsr, samples))
		v->audible = false;

	/* The hardware goes on playing silently. This only matters for the
	 * interrupts. */
	if (!v->audible && !irq) {
		v->running = false;
		return;
	}

	while (samples) {
		/* Don't let the position overflow */
		nb = min_u(samples, 0x4000);
		samples -= nb;

		from = v->pos + 1;
		v->pos += nb * v->pitch;

		while (v->pos >= v->seg.end << POS_SHIFT) {
			if (irq && irq_in_range(from, (v->seg.end << POS_SHIFT) - 1))
				do_irq(0);

			from = voice_loop(v);
		}

		if (irq && irq_in_range(from, v->pos))
			do_irq(0);
	}
}

static void flush_writes(void);

static void voices_start(uint32_t mask, uint32_t cycles)
{
	unsigned int i, block;
	uint32_t hw_mask = 0;
	struct voice *v;

	flush_writes();

	for (i = 0; i < NUM_VOICES; i++) {
		if (!(mask & (1u << i)))
			continue;

		v = &voices[i];
		block = (spu_regs[(i * 0x10 + 6) / 2] & ~1) * 8 / BLOCK_SIZE;
		if (!block)
			continue;

		v->running = true;
		v->audible = block >= FIRST_BLOCK;
		v->ignore_loop = false;
		v->cycles = cycles;
		v->pos = (block * BLOCK_SAMPLES) << POS_SHIFT;
		v->adsr.state = ADSR_ATTACK;
		v->adsr.vol = 0;
		v->adsr.counter = 0;
		voice_find_segment(v, block);

		if (irq_enabled() && irq_in_range(v->pos, v->pos))
			do_irq(0);

		if (v->audible) {
			v->hw_start = block * BLOCK_SAMPLES;
			hw_mask |= 1u << i;
		}
	}

	if (hw_mask) {
		hw_start_voices(hw_mask);
		schedule(cycles, UPDATE_SAMPLES);
	}
}

static void voices_release(uint32_t mask, uint32_t cycles)
{
	struct voice *v;

	for (v = voices; mask; v++, mask >>= 1) {
		if (!(mask & 1))
			continue;

		voice_sync(v, cycles);
		if (v->audible) {
			v->adsr.state = ADSR_RELEASE;
			v->adsr.counter = 0;
			schedule(cycles, UPDATE_SAMPLES);
		}
	}
}

/* Bring everything up to date, and tell the AICA about it */
static void update(uint32_t cycles)
{
	uint32_t restart = 0;
	struct voice *v;
	g2_ctx_t ctx;

	for (v = voices; v < &voices[NUM_VOICES]; v++) {
		voice_sync(v, cycles);

		if (v->audible && !v->hw_restart)
			voice_continue(v);
		if (v->audible && v->hw_restart)
			restart |= 1u << (v - voices);
	}

	if (restart)
		hw_start_voices(restart);

	ctx = g2_lock();
	for (v = voices; v < &voices[NUM_VOICES]; v++) {
		if (!v->pair)
			continue;

		voice_update_hw(v);

		if (!v->audible) {
			pair_free(v->pair);
			v->pair = NULL;
		}
	}

	if (free_ready != free_count)
		hw_key_execute();
	stream_update_hw();
	if (reverb_changed)
		reverb_update();
	g2_unlock(ctx);
}

/* Stop the channels left to finish their sample, once per frame */
static void stop_drained(void)
{
	struct pair *pair;
	g2_ctx_t ctx;

	ctx = g2_lock();
	for (pair = pairs; pair < &pairs[NUM_PAIRS]; pair++) {
		if (pair->draining && !--pair->draining)
			pair_free(pair);
	}
	g2_unlock(ctx);
}

/* Interrupts from the transfer address and the capture buffers */
static void time_sync(uint32_t cycles)
{
	int32_t diff = cycles - time_cycles;
	unsigned int samples, left;

	if (diff < CYCLES_PER_SAMPLE)
		return;

	samples = (uint32_t)diff / CYCLES_PER_SAMPLE;
	time_cycles += samples * CYCLES_PER_SAMPLE;

	if (irq_enabled() && irq_addr < 0x1000) {
		left = (irq_addr / 2 - capture_pos) & 0x1ff;
		if (left && left <= samples)
			do_irq(0);
	}

	if (dma_active && (int32_t)(dma_end_cycles - cycles) < 0)
		dma_active = false;
	if (!dma_active && spu_addr == irq_addr)
		do_irq(0);

	capture_pos = (capture_pos + samples) & 0x1ff;
	spu_stat = (spu_stat & ~0x800) | ((capture_pos << 3) & 0x800);
}

/* Number of samples until a voice gets to a position ahead of it */
static unsigned int samples_until(const struct voice *v, uint32_t dist)
{
	return dist / v->pitch + 1;
}

static void schedule_next(uint32_t cycles)
{
	unsigned int next = SAMPLES_PER_FRAME;
	uint32_t irq_pos = irq_addr / BLOCK_SIZE * BLOCK_SAMPLES;
	struct adsr_rate rate;
	const struct voice *v;
	uint32_t end;

	for (v = voices; v < &voices[NUM_VOICES]; v++) {
		if (!v->running)
			continue;

		if (v->audible && adsr_get_rate(&v->adsr, &rate)
		    && rate.shift < 5)
			next = min_u(next, UPDATE_SAMPLES);

		if (!v->pitch)
			continue;

		end = (v->seg.end << POS_SHIFT) - v->pos;

		/* The AICA has to be told where to go next */
		if (v->audible && !v->hw_loop && v->seg.repeat)
			next = min_u(next, samples_until(v, end));

		if (!irq_enabled() || irq_pos >= v->seg.end)
			continue;

		if (irq_pos << POS_SHIFT > v->pos)
			next = min_u(next, samples_until(v,
					(irq_pos << POS_SHIFT) - v->pos));
		else if (irq_pos >= v->seg.loop)
			next = min_u(next, samples_until(v, end
					+ ((irq_pos - v->seg.loop) << POS_SHIFT)));
	}

	if (irq_enabled() && irq_addr < 0x1000) {
		end = (irq_addr / 2 - capture_pos) & 0x1ff;
		if (end)
			next = min_u(next, end);
	}

	if (next < SAMPLES_PER_FRAME)
		schedule(cycles, next);
}

/* Sound RAM */

/* The data at these blocks changed */
static void blocks_changed(unsigned int block, unsigned int end)
{
	uint32_t first = block * BLOCK_SAMPLES, last = end * BLOCK_SAMPLES;
	struct voice *v;

	decode_blocks(block, end);

	for (v = voices; v < &voices[NUM_VOICES]; v++) {
		if (!v->audible)
			continue;

		if (first < v->hw_end && last > min_u(v->pos >> POS_SHIFT,
						      v->hw_loop_start)) {
			voice_find_segment(v, (v->pos >> POS_SHIFT)
					   / BLOCK_SAMPLES);
			voice_replan(v);
		}
	}
}

static void flush_writes(void)
{
	unsigned int block = dirty_first, end = dirty_end;

	if (end) {
		dirty_first = dirty_end = 0;
		blocks_changed(block, end);
	}
}

static void write_data(uint16_t val)
{
	unsigned int block = spu_addr / BLOCK_SIZE;

	/* Written one after the other, so they are decoded in one go later */
	if (dirty_end && block + 1 != dirty_end && block != dirty_end)
		flush_writes();
	if (!dirty_end)
		dirty_first = block;
	dirty_end = block + 1;

	memcpy(&spu_ram[spu_addr], &val, sizeof(val));
	spu_addr = (spu_addr + 2) & (RAM_SIZE - 2);

	if (spu_addr == irq_addr)
		do_irq(0);
}

static void dma_done(uint32_t addr, unsigned int len, uint32_t cycles,
		     unsigned int cycles_per_byte)
{
	unsigned int irq_after = (irq_addr - addr) & (RAM_SIZE - 1);

	if (irq_after < len)
		do_irq(irq_after * cycles_per_byte);

	dma_end_cycles = cycles + len * 10;
	dma_active = true;
}

void SPUwriteDMAMem(unsigned short *addr, int size, unsigned int cycles)
{
	unsigned int len, left = size * 2;
	const uint8_t *src = (const uint8_t *)addr;
	uint32_t start = spu_addr;

	flush_writes();

	for (; left; left -= len) {
		len = min_u(left, RAM_SIZE - spu_addr);
		memcpy(&spu_ram[spu_addr], src, len);

		blocks_changed(spu_addr / BLOCK_SIZE,
			       (spu_addr + len + BLOCK_SIZE - 1) / BLOCK_SIZE);

		src += len;
		spu_addr = (spu_addr + len) & (RAM_SIZE - 1);
	}

	/* Matches the timing in psxdma.c */
	dma_done(start, size * 2, cycles, 4);
}

void SPUreadDMAMem(unsigned short *addr, int size, unsigned int cycles)
{
	unsigned int len, left = size * 2;
	uint8_t *dst = (uint8_t *)addr;
	uint32_t start = spu_addr;

	for (; left; left -= len) {
		len = min_u(left, RAM_SIZE - spu_addr);
		memcpy(dst, &spu_ram[spu_addr], len);

		dst += len;
		spu_addr = (spu_addr + len) & (RAM_SIZE - 1);
	}

	dma_done(start, size * 2, cycles, 1);
}

/* Registers */

static unsigned int volume_attenuation(uint16_t val)
{
	int vol;

	if (val & 0x8000) {
		/* The sweeps aren't done. Use a fixed volume instead: loud if
		 * it goes up, low if it goes down. */
		vol = (val & 0x2000) ? 0x1000 : 0x3000;
	} else {
		/* 15 bits, signed. The AICA can't invert the phase. */
		vol = (int16_t)(val << 1) >> 1;
		if (vol < 0)
			vol = -vol;
	}

	return attenuation(vol, 14);
}

static void write_voice_register(unsigned int nb, unsigned int reg,
				 uint16_t val, uint32_t cycles)
{
	struct voice *v = &voices[nb];

	switch (reg) {
	case 0x0:
	case 0x2:
		v->att[reg / 2] = volume_attenuation(val);
		break;
	case 0x4:
		voice_sync(v, cycles);
		v->pitch = val > 0x3fff ? 0x3fff : val;
		break;
	case 0x8:
		voice_sync(v, cycles);
		v->adsr.lo = val;
		break;
	case 0xa:
		voice_sync(v, cycles);
		v->adsr.hi = val;
		break;
	case 0xe:
		voice_sync(v, cycles);
		v->loop_addr = (val & ~1) * 8;
		v->ignore_loop = true;
		if (v->running) {
			v->seg.loop = v->loop_addr / BLOCK_SIZE * BLOCK_SAMPLES;
			if (v->audible)
				voice_replan(v);
		}
		break;
	default:
		return;
	}

	if (v->audible)
		schedule(cycles, UPDATE_SAMPLES / 2);
}

static void write_control(uint16_t val, uint32_t cycles)
{
	bool irq = irq_enabled();
	struct voice *v;

	for (v = voices; v < &voices[NUM_VOICES]; v++)
		voice_sync(v, cycles);

	spu_ctrl = val;
	spu_stat = (spu_stat & ~0xbf) | (val & 0x3f) | ((val << 2) & 0x80);
	if (!(val & CTRL_IRQ))
		spu_stat &= ~STAT_IRQ;

	schedule(cycles, UPDATE_SAMPLES / 2);
	if (!irq && irq_enabled())
		schedule_next(cycles);
}

static void write_noise(uint32_t mask, uint32_t cycles)
{
	uint32_t changed = mask ^ noise_mask;
	struct voice *v;

	noise_mask = mask;

	for (v = voices; changed; v++, changed >>= 1) {
		if (!(changed & 1) || !v->audible)
			continue;

		voice_sync(v, cycles);
		v->hw_start = v->pos >> POS_SHIFT;
		v->hw_restart = true;
		schedule(cycles, 1);
	}
}

void SPUwriteRegister(unsigned long reg, unsigned short val,
		      unsigned int cycles)
{
	unsigned int idx;
	uint16_t old;

	reg &= 0xffe;
	if (reg < 0xc00)
		return;

	idx = (reg - 0xc00) / 2;
	old = spu_regs[idx];
	spu_regs[idx] = val;

	if (reg < 0xd80) {
		/* Writing the loop address always has an effect */
		if (old != val || (reg & 0xf) == 0xe)
			write_voice_register((reg - 0xc00) >> 4, reg & 0xf,
					     val, cycles);
		return;
	}

	switch (reg) {
	case H_SPUmvolL:
	case H_SPUmvolR:
		master_att[(reg - H_SPUmvolL) / 2] = volume_attenuation(val);
		/* The current volume can be read back */
		spu_regs[(reg - H_SPUmvolL + H_SPUcmvolL - 0xc00) / 2] = val << 1;
		schedule(cycles, UPDATE_SAMPLES / 2);
		break;
	case H_SPUon1:
	case H_SPUon2:
		if (val) {
			keyon_cycles = cycles;
			voices_start(reg == H_SPUon1 ? val : (val & 0xff) << 16,
				     cycles);
		}
		break;
	case H_SPUoff1:
	case H_SPUoff2:
		/* Ignored right after a key on */
		if (cycles - keyon_cycles < CYCLES_PER_SAMPLE + 18)
			val &= ~spu_regs[idx - 2];
		voices_release(reg == H_SPUoff1 ? val : (val & 0xff) << 16,
			       cycles);
		break;
	case H_Noise1:
		write_noise((noise_mask & ~0xffff) | val, cycles);
		break;
	case H_Noise2:
		write_noise((noise_mask & 0xffff) | (val & 0xff) << 16, cycles);
		break;
	case H_RVBon1:
		reverb_mask = (reverb_mask & ~0xffff) | val;
		schedule(cycles, UPDATE_SAMPLES / 2);
		break;
	case H_RVBon2:
		reverb_mask = (reverb_mask & 0xffff) | (val & 0xff) << 16;
		schedule(cycles, UPDATE_SAMPLES / 2);
		break;
	case H_SPUirqAddr:
		irq_addr = (uint32_t)val << 3;
		if (irq_enabled())
			schedule_next(cycles);
		break;
	case H_SPUaddr:
		spu_addr = (uint32_t)val << 3;
		break;
	case H_SPUdata:
		write_data(val);
		break;
	case H_SPUctrl:
		write_control(val, cycles);
		break;
	case H_CDLeft:
	case H_CDRight:
		stream_set_volumes();
		if (cdda_cb)
			cdda_cb((reg - H_CDLeft) / 2, val);
		schedule(cycles, UPDATE_SAMPLES / 2);
		break;
	case H_SPUrvolL:
	case H_SPUrvolR:
	case H_SPUReverbAddr:
	case H_Reverb ... H_Reverb + 0x3e:
		if (old != val) {
			reverb_changed = true;
			schedule(cycles, UPDATE_SAMPLES / 2);
		}
		break;
	default:
		break;
	}
}

unsigned short SPUreadRegister(unsigned long reg, unsigned int cycles)
{
	struct voice *v;
	uint16_t val;

	reg &= 0xffe;
	if (reg < 0xc00)
		return 0;

	if (reg < 0xd80) {
		v = &voices[(reg - 0xc00) >> 4];

		switch (reg & 0xf) {
		case 0xc:
			voice_sync(v, cycles);
			return v->audible ? v->adsr.vol : 0;
		case 0xe:
			return v->loop_addr >> 3;
		default:
			break;
		}
	}

	switch (reg) {
	case H_SPUctrl:
		return spu_ctrl;
	case H_SPUstat:
		return spu_stat;
	case H_SPUaddr:
		return spu_addr >> 3;
	case H_SPUdata:
		memcpy(&val, &spu_ram[spu_addr], sizeof(val));
		spu_addr = (spu_addr + 2) & (RAM_SIZE - 2);
		return val;
	default:
		return spu_regs[(reg - 0xc00) / 2];
	}
}

void SPUasync(unsigned int cycle, unsigned int flags)
{
	event_pending = false;

	flush_writes();
	time_sync(cycle);
	if (flags & 1) {
		stop_drained();
		stream_frame(cycle);
	}
	update(cycle);
	schedule_next(cycle);
}

/* Fill the noise buffer with what the PSX's generator gives */
static void init_noise(void)
{
	static int16_t buf[NOISE_SAMPLES / 16] __attribute__((aligned(32)));
	unsigned int i, j, bit;
	uint16_t val = 1;

	for (i = 0; i < NOISE_SAMPLES; i += NOISE_SAMPLES / 16) {
		for (j = 0; j < NOISE_SAMPLES / 16; j++) {
			bit = 0x69696969 >> ((val >> 10) & 0x1f);
			bit ^= val >> 15;
			val = (val << 1) | (bit & 1);
			buf[j] = val;
		}

		spu_memload_sq(sample_to_aica(i), buf, sizeof(buf));
	}
}

static void init_channels(void)
{
	struct pair *pair;
	unsigned int i;
	g2_ctx_t ctx = g2_lock();

	for (i = 0; i < NUM_PAIRS; i++) {
		pair = &pairs[i];
		pair->chn = i * 2;
		pair->draining = 0;
		pair->ctrl = 0;
		pair->pitch = 0xffff;
		pair->level[0] = pair->level[1] = LEVEL_UNKNOWN;
		free_pairs[i] = pair;

		/* The envelope goes up and down at once, and stays up */
		pair_write(pair, CHN_ENV1, 0x1f);
		pair_write(pair, CHN_ENV2, 0x1f);
		pair_write(pair, CHN_LFO, 0);
		pair_write(pair, CHN_DSP, 0);
		pair->reverb = false;

		/* Full volume, one on each side */
		hw_write(pair->chn, CHN_PAN, 0xf1f);
		hw_write(pair->chn + 1, CHN_PAN, 0xf0f);
	}

	free_count = free_ready = NUM_PAIRS;

	stream_init();

	g2_unlock(ctx);
}

long SPUinit(void)
{
	unsigned int i;

	for (i = 0; i < 64; i++)
		att_lut[i] = 128.5f - 128.0f * log2f(1.0f + i / 64.0f);

	memset(voices, 0, sizeof(voices));
	memset(spu_ram, 0, sizeof(spu_ram));
	memset(spu_regs, 0, sizeof(spu_regs));
	memset(end_flags, 0, sizeof(end_flags));
	memset(loop_flags, 0, sizeof(loop_flags));
	spu_ctrl = spu_stat = 0;
	spu_addr = irq_addr = 0;
	noise_mask = reverb_mask = 0;
	dirty_first = dirty_end = 0;
	hist_block = 0;
	dma_active = event_pending = false;
	master_att[0] = master_att[1] = ATT_SILENT;

	for (i = 0; i < NUM_VOICES; i++)
		voices[i].att[0] = voices[i].att[1] = ATT_SILENT;

	/* This also stops all the channels. KOS's own endless loop jumps before
	 * address zero, that is to the end of the RAM where the samples are.
	 * Use one that stays where it is. */
	spu_disable();
	spu_memset_sq(0, ARM_LOOP, 32);
	spu_enable();

	spu_memset_sq(SAMPLES_MEM, 0, NUM_BLOCKS * BLOCK_BYTES);

	init_noise();
	init_channels();
	reverb_init();

	return 0;
}

long SPUshutdown(void)
{
	g2_ctx_t ctx;

	/* The reverb would go on without the channels */
	ctx = g2_lock();
	aica_write(AICA_EFFECT_OUT, 0);
	aica_write(AICA_EFFECT_OUT + 4, 0);
	g2_unlock(ctx);

	spu_disable();
	spu_enable();

	return 0;
}

long SPUopen(void)
{
	return 0;
}

long SPUclose(void)
{
	return 0;
}

/* Load only. Called first to get the address of the sound RAM, then again once
 * it's filled. The voices that were playing aren't started again. */
long SPUfreeze(int mode, SPUFreeze_t *pF, unsigned short **ram,
	       void *pF2, unsigned int cycles)
{
	unsigned long reg;
	uint16_t val;

	if (mode != 0)
		return 0;

	if (!pF) {
		*ram = (unsigned short *)spu_ram;
		return 1;
	}

	for (reg = 0xc00; reg < 0xc00 + sizeof(pF->SPUPorts); reg += 2) {
		/* This would write to the sound RAM */
		if (reg == H_SPUdata)
			continue;
		/* These would start or stop the voices */
		if (reg >= H_SPUon1 && reg <= H_SPUoff2)
			continue;

		memcpy(&val, &pF->SPUPorts[reg - 0xc00], sizeof(val));
		SPUwriteRegister(reg, val, cycles);
	}

	stream_stop();
	time_cycles = cycles;
	keyon_cycles = cycles - RAM_SIZE;
	blocks_changed(0, NUM_BLOCKS);

	return 1;
}

void SPUplayADPCMchannel(void *ptr, unsigned int cycles, int is_start)
{
	const xa_decode_t *xa = ptr;

	if (!xa || !xa->freq)
		return;

	if (is_start)
		stream_stop();
	if (xa->nsamples)
		stream_play(xa->pcm, xa->nsamples, xa->freq, xa->stereo,
			    true);
}

void SPUsetCDvol(unsigned char ll, unsigned char lr,
		 unsigned char rl, unsigned char rr, unsigned int cycle)
{
	g2_ctx_t ctx;

	stream.vol[0][0] = ll;
	stream.vol[0][1] = lr;
	stream.vol[1][0] = rl;
	stream.vol[1][1] = rr;
	stream_set_volumes();

	ctx = g2_lock();
	stream_update_hw();
	g2_unlock(ctx);
}

int SPUplayCDDAchannel(short *pcm, int nbytes, unsigned int cycle, int is_start)
{
	if (!pcm || nbytes <= 0)
		return -1;

	if (is_start)
		stream_stop();

	stream_play(pcm, nbytes / 4, 44100, true, false);

	return 0;
}

void SPUregisterCallback(void (*cb)(int))
{
	irq_cb = cb;
}

void SPUregisterCDDAVolume(void (*cb)(short, short))
{
	cdda_cb = cb;
}

void SPUregisterScheduleCb(void (*cb)(unsigned int))
{
	schedule_cb = cb;
}
