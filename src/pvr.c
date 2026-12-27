// SPDX-License-Identifier: GPL-2.0-only
/*
 * PowerVR powered hardware renderer - gpulib interface
 *
 * Copyright (C) 2024 Paul Cercueil <paul@crapouillou.net>
 */

#include <arch/cache.h>
#include <dc/matrix.h>
#include <dc/pvr.h>
#include <dc/video.h>
#include <gpulib/gpu.h>
#include <gpulib/gpu_timing.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <kos/regfield.h>
#include <kos/string.h>

#include "bloom-config.h"
#if WITH_SH4_SNAPSHOT
#include <arch/timer.h>
uint64_t sh4snap_wait_ns;	/* time blocked on the PowerVR (sh4snap.c) */
uint32_t sh4snap_cnt[16];	/* renderer event counts (sh4snap.c names them) */
#define SNAPCNT(i, n) (sh4snap_cnt[i] += (n))
extern _Bool sh4snap_lab;
void sh4snap_pvr_idle(void);
#define SNAP_WAIT(call) do { if (sh4snap_lab) { sh4snap_pvr_idle(); call; break; } \
	uint64_t t_ = timer_ns_gettime64(); call; sh4snap_wait_ns += timer_ns_gettime64() - t_; } while (0)
#else
#define SNAP_WAIT(call) call
#define SNAPCNT(i, n) do { } while (0)
#endif
#include "emu.h"
#include "pvr.h"

#if ENABLE_THREADED_RENDERER
#include "../deps/pcsx_rearmed/plugins/gpulib/gpulib_thread_if.h"
#define do_cmd_list real_do_cmd_list
#define renderer_init real_renderer_init
#define renderer_finish real_renderer_finish
#define renderer_sync_ecmds real_renderer_sync_ecmds
#define renderer_update_caches real_renderer_update_caches
#define renderer_flush_queues real_renderer_flush_queues
#define renderer_set_interlace real_renderer_set_interlace
#define renderer_set_config real_renderer_set_config
#define renderer_notify_res_change real_renderer_notify_res_change
#define renderer_notify_update_lace real_renderer_notify_update_lace
#define renderer_sync real_renderer_sync
#define ex_regs scratch_ex_regs
#endif

#define FRAME_WIDTH 1024
#define FRAME_HEIGHT 512

#define DEBUG 0

#define pvr_printf(...) do { if (DEBUG) printf(__VA_ARGS__); } while (0)

#define container_of(ptr, type, member) \
	((type *)((void *)(ptr) - offsetof(type, member)))

#define sizeof_field(type, member) \
	sizeof(((type *)0)->member)

#define ARRAY_SIZE(x)	(sizeof(x) / sizeof((x)[0]))

#define CODEBOOK_AREA_SIZE (256 * 256)

#define NB_CODEBOOKS_4BPP   \
	((CODEBOOK_AREA_SIZE - 1792) / sizeof(struct pvr_vq_codebook_4bpp))
#define NB_CODEBOOKS_8BPP   \
	(CODEBOOK_AREA_SIZE / sizeof(struct pvr_vq_codebook_8bpp))

#define FILTER_MODE (WITH_BILINEAR ? PVR_FILTER_BILINEAR : PVR_FILTER_NONE)

#define CLUT_IS_MASK BIT(15)

/* These reduce the visible gaps in the seams between polys.
 * They probably correspond to something but I don't know what. */
#define COORDS_U_OFFSET (1.0f / 2048.0f)
#define COORDS_V_OFFSET (1.0f / 32768.0f)

#define __pvr __attribute__((section(".sub0")))

/* DIRECT_GP0: draw each GP0 command when do_cmd_list() receives it, instead
 * of copying it to cmdbuf and parsing it again at the end of the frame. Same
 * commands, same order, same TA stream. Only when that can't stall: if the
 * PVR can't take a new scene yet, the commands are queued (see draw_direct). */
/* STUB_TEX: experiment only. No texture/palette uploads, no codebook search,
 * no VRAM-write invalidation: textures render wrong, to measure their cost. */
#ifndef STUB_TEX
#define STUB_TEX 0
#endif
#ifndef DIRECT_GP0
#define DIRECT_GP0 1
#endif
/* FLOOR_TEST: throwaway measurement. Every GP0 polygon goes from the PS1 command
 * list straight to the TA: no copy to cmdbuf, no second parse, no texture, clip,
 * blending or mask handling. The picture is wrong; only the time means anything. */
#ifndef FLOOR_TEST
#define FLOOR_TEST 0
#endif
#define DRAW_IN_LIST (DIRECT_GP0 || FLOOR_TEST)
#if WITH_SH4_SNAPSHOT
#define SNAP_NO_PVR sh4snap_no_pvr
#else
#define SNAP_NO_PVR 0
#endif
static void matrix_save(void);
static void matrix_restore(void);
static void tex_col_lut_init(void);

/* The small functions the polygon path calls all the time: hot_text.ld puts them
 * between the list walk and fast_tex.S, all within one I-cache size. */
#define __gpuhot __attribute__((section(".text.gpuhot")))

#ifndef FAST_TEX
#define FAST_TEX 1
#endif

#ifndef FAST_POLY
#define FAST_POLY 1
#endif

/* UNTEXTURED-ONLY MODE -- A CACHE EXPERIMENT, NOT A FEATURE.
 *
 * `.sub0` is 8 KiB and aligned to the icache, which is also 8 KiB and direct
 * mapped -- so while these functions run they occupy EVERY line of it and
 * nothing else survives.  The profile shows the consequence in the wrong
 * place: the renderer itself stalls least (istall index 0.45-0.81) precisely
 * because it evicts everyone, and the bill lands on the emitted code that has
 * to fault its working set back in afterwards (index 1.14, the worst group).
 *
 * This cuts the textured paths out of the five `__pvr` functions so the
 * section spans a fraction of the cache instead of all of it.  The stream is
 * still PARSED exactly as before -- `buf` advances over UV words whether or
 * not they are used -- so the geometry stays correct and the comparison
 * measures cache behaviour rather than a different workload.
 *
 * The output is wrong on purpose: every textured surface draws flat.  Set to
 * 0 to get the renderer back. */
#ifndef PVR_UNTEX_ONLY
#define PVR_UNTEX_ONLY 0
#endif

typedef struct pvr_vertex_part2 {
	float u1;
	float v1;
	uint32_t argb;
	uint32_t oargb;
} pvr_vertex_part2_t;

union PacketBuffer {
	uint32_t U4[16];
	uint16_t U2[32];
	uint8_t  U1[64];
};

struct pvr_vq_codebook_4bpp {
	uint64_t palette[16];
	uint64_t _[16];
};

struct pvr_vq_codebook_8bpp {
	uint64_t palette[256];
};

struct texture_vq {
	union {
		struct {
			struct pvr_vq_codebook_4bpp codebook4[NB_CODEBOOKS_4BPP];
			char _pad[1792];
		};
		struct pvr_vq_codebook_8bpp codebook8[NB_CODEBOOKS_8BPP];
	};
	uint8_t frame[];
};

_Static_assert(sizeof_field(struct texture_vq, codebook4) + 1792
	       == sizeof_field(struct texture_vq, codebook8));

enum texture_bpp {
	TEXTURE_4BPP,
	TEXTURE_8BPP,
	TEXTURE_16BPP,
};

struct texture_settings {
	enum texture_bpp bpp :2;
	unsigned int mask_x :5;
	unsigned int mask_y :5;
	unsigned int offt_x :5;
	unsigned int offt_y :5;
};

struct texture_page {
	struct texture_settings settings;
	uint16_t inval_counter;
	union {
		pvr_ptr_t tex;
		struct texture_vq *vq;
	};
	uint64_t block_mask;
	uint64_t inuse_mask;
	uint64_t old_inuse_mask;
};

struct texture_page_16bpp {
	struct texture_page base;
	uint64_t bgload_mask;
	bool is_mask;
};

struct texture_clut {
	uint16_t clut;
	uint16_t inval_counter;
	/* inval counter value up to which the CLUT's own VRAM words are known
	 * unchanged (see clut_rect_changed()) */
	uint16_t checked;
	/* at least one entry was loaded as a transparent pixel */
	bool has_tr;
};

struct texture_page_8bpp {
	struct texture_page base;
	unsigned int nb_cluts;
	struct texture_clut clut[NB_CODEBOOKS_8BPP];
};

struct texture_page_4bpp {
	struct texture_page base;
	unsigned int nb_cluts;
	struct texture_clut clut[NB_CODEBOOKS_4BPP];
};

enum blending_mode {
	BLENDING_MODE_HALF,
	BLENDING_MODE_ADD,
	BLENDING_MODE_SUB,
	BLENDING_MODE_QUARTER,
	BLENDING_MODE_NONE,
};

struct vertex_coords {
	int16_t x;
	int16_t y;
	uint16_t u;
	uint16_t v;
};

struct square_fcoords {
	float x[4];
	float y[4];
	float u[4];
	float v[4];
};

struct cube_vertex {
	float x, y, z;
};

struct clip_area {
	int16_t x1, x2, y1, y2;
	uint16_t zoffset;
};

#define POLY_BRIGHT		BIT(0)
#define POLY_IGN_MASK		BIT(1)
#define POLY_SET_MASK		BIT(2)
#define POLY_CHECK_MASK		BIT(3)
#define POLY_TEXTURED		BIT(4)
#define POLY_4VERTEX		BIT(5)
#define POLY_FB			BIT(6)
#define POLY_NOCLIP		BIT(7)
#define POLY_TILECLIP		BIT(8)
#define POLY_TA_DATA		BIT(9)	/* finished TA data in pt_buf */

struct poly {
	alignas(32)
	uint8_t texpage_id;
	enum texture_bpp bpp :8;
	enum blending_mode blending_mode :8;
	uint8_t _pad;
	uint16_t flags;
	uint16_t clut;
	uint16_t zoffset;
	uint16_t voffset;
	pvr_ptr_t tex;
	uint32_t colors[4];
	struct vertex_coords coords[4];
};

_Static_assert(sizeof(struct poly) == 64, "Invalid size");

struct pvr_renderer {
	uint32_t gp1;
	uint32_t new_gp1;

	unsigned int zoffset;

	/* The draw area as the clip checks want it: a side that is also a side
	 * of the screen is wide open, the screen itself cuts there. */
	int16_t clip_x1;
	int16_t clip_y1;
	int16_t clip_x2;
	int16_t clip_y2;

	int16_t draw_dx;
	int16_t draw_dy;
	int16_t draw_offt_x;
	int16_t draw_offt_y;
	int16_t start_x, start_y, view_x, view_y;

	uint32_t new_frame :1;
	uint32_t has_bg :1;

	uint32_t set_mask :1;
	uint32_t check_mask :1;

	uint32_t clip_test :1;

	uint32_t page_x :4;
	uint32_t page_y :1;
	enum blending_mode blending_mode :3;

	uint16_t inval_counter;
	uint16_t inval_counter_at_start;

	struct texture_settings settings;

	struct texture_page_16bpp textures16_mask[32];
	struct texture_page_16bpp textures16[32];
	struct texture_page_8bpp textures8[32];
	struct texture_page_4bpp textures4[32];

	pvr_ptr_t reap_list[2][32 * 4];
	unsigned int reap_bank, to_reap[2];

	/* polybuf is filled from both ends: PT polys from the start, TR polys
	 * from the end. */
	unsigned int polybuf_cnt_start;
	unsigned int polybuf_cnt_end;

	/* pt_buf, in 32-byte units: PT list from the start, the additive passes
	 * of bright polys (TR list) from the end */
	unsigned int pt_cnt;
	unsigned int add_end;
	pvr_ptr_t pt_old_tex;

	unsigned int nb_clips;
	struct clip_area clips[64];

	unsigned int cmdbuf_offt;
	bool old_blending_is_none;
	uint16_t old_flags;
	pvr_ptr_t old_tex;

	pvr_ptr_t fake_tex;

	int16_t draw_x1;
	int16_t draw_y1;
	int16_t draw_x2;
	int16_t draw_y2;
};

static void process_poly(struct poly *poly, bool scissor);
static void poly_enqueue(pvr_list_t list, const struct poly *poly);

/* WHERE THE HOT DATA IS.  The data cache is 16 KiB and direct-mapped: two things
 * used for every polygon that are a multiple of 16 KiB apart throw each other out
 * every time, and any change to Bloom can move them there.  So the renderer's hot
 * variables have a fixed place: hot_text.ld puts HOT_DATA(1) to HOT_DATA(4) in that
 * order, from a 16 KiB boundary, and the lines they end up on (0x400-0xfff and from
 * 0x2800) aren't the busy ones of pvr, which starts on such a boundary too, or of
 * the stack, which is at the end of one. */
#define HOT_DATA(n)	__attribute__((section(".data.gpuhot" #n)))

static uint8_t hot_pad1[0x400] HOT_DATA(1) __attribute__((used, aligned(16384)));
static uint8_t hot_pad3[0x1800] HOT_DATA(3) __attribute__((used, aligned(32)));

static struct pvr_renderer pvr __attribute__((aligned(16384)));

alignas(32) static matrix_t matrix_bak;

static struct poly polybuf[POLY_BUFFER_SIZE / sizeof(struct poly)];

/* Hybrid rendering sends the OP list directly. The fast path's polygons that need
 * the PT list are transformed right away, stored here as TA data, and copied
 * to the TA once the other lists are done. */
#define PT_BUF_CNT (WITH_HYBRID_RENDERING ? 6144 : 0)
static struct pt_line {
	alignas(32) uint32_t w[8];
} pt_buf[PT_BUF_CNT];

static uint32_t cmdbuf[32768] __attribute__((aligned(32)));	/* whole cache lines: cmdbuf_append uses movca.l */

alignas(4) static const uint16_t fake_tex_data[] = {
	/* Alternating 0x8000 / 0x0000 but pre-twiddled */
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
	0x8000, 0x8000, 0x0000, 0x0000, 0x8000, 0x8000, 0x0000, 0x0000,
};

static const struct square_fcoords fb_render_coords_mask = {
	.x = { 0.0f, 640.0f, 0.0f, 640.0f },
	.y = { 0.0f, 0.0f, 480.0f, 480.0f },
	.u = { 0.0f, 640.0f / 8.0f, 0.0f, 640.0f / 8.0f },
	.v = { 0.0f, 0.0f, 480.0f / 8.0f, 480.0f / 8.0f },
};

static const struct square_fcoords fb_fcoords_left = {
	.x = { 0.0f, 320.0f, 0.0f, 320.0f },
	.y = { 0.0f, 0.0f, 480.0f, 480.0f },
	.u = { 0.0f, 640.0f / 1024.0f, 0.0f, 640.0f / 1024.0f },
	.v = { 0.0f, 0.0f, 960.0f / 1024.0f, 960.0f / 1024.0f },
};

static const struct square_fcoords fb_fcoords_right = {
	.x = { 320.0f, 640.0f, 320.0f, 640.0f },
	.y = { 0.0f, 0.0f, 480.0f, 480.0f },
	.u = { 0.0f, 640.0f / 1024.0f, 0.0f, 640.0f / 1024.0f },
	.v = { 1.0f / 1024.0f, 1.0f / 1024.0f, 961.0f / 1024.0f, 961.0f / 1024.0f },
};

static pvr_poly_hdr_t fake_tex_header = {
	.m0 = {
		.txr_en = true,
		.auto_strip_len = true,
		.list_type = PVR_LIST_TR_POLY,
		.hdr_type = PVR_HDR_POLY,
	},
	.m1 = {
		.txr_en = true,
		.depth_cmp = PVR_DEPTHCMP_GREATER,
	},
	.m2 = {
		.v_size = PVR_UV_SIZE_8,
		.u_size = PVR_UV_SIZE_8,
		.shading = PVR_TXRENV_REPLACE,
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ZERO,
		.blend_src = PVR_BLEND_ONE,
	},
	.m3 = {
		.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
	},
};

static pvr_poly_hdr_t frontbuf_step1_header = {
	.m0 = {
		.txr_en = true,
		.auto_strip_len = true,
		.list_type = PVR_LIST_TR_POLY,
		.hdr_type = PVR_HDR_POLY,
	},
	.m1 = {
		.txr_en = true,
		.depth_cmp = PVR_DEPTHCMP_GREATER,
	},
	.m2 = {
		.v_size = PVR_UV_SIZE_1024,
		.u_size = PVR_UV_SIZE_1024,
		.shading = PVR_TXRENV_REPLACE,
		.txralpha_dis = true,
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ZERO,
		.blend_src = PVR_BLEND_DESTALPHA,
	},
};

static pvr_poly_hdr_t frontbuf_step2_header = {
	.m0 = {
		.txr_en = true,
		.auto_strip_len = true,
		.list_type = PVR_LIST_TR_POLY,
		.hdr_type = PVR_HDR_POLY,
	},
	.m1 = {
		.txr_en = true,
		.depth_cmp = PVR_DEPTHCMP_GREATER,
	},
	.m2 = {
		.v_size = PVR_UV_SIZE_1024,
		.u_size = PVR_UV_SIZE_1024,
		.shading = PVR_TXRENV_REPLACE,
		.txralpha_dis = true,
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ONE,
		.blend_src = PVR_BLEND_INVDESTALPHA,
	},
};

static const pvr_poly_hdr_t op_black_header = {
	.m0 = {
		.auto_strip_len = true,
		.list_type = PVR_LIST_OP_POLY,
		.hdr_type = PVR_HDR_POLY,
	},
	.m1 = {
		.depth_cmp = PVR_DEPTHCMP_ALWAYS,
	},
	.m2 = {
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ZERO,
		.blend_src = PVR_BLEND_ONE,
	},
};

void pvr_renderer_init(void)
{
	unsigned int i;

	pvr_printf("PVR renderer init\n");

	tex_col_lut_init();

	pvr_txr_set_stride(640);

	if (WITH_MAGENTA_BG)
		pvr_set_bg_color(1.0f, 0.0f, 1.0f);

	memset(&pvr, 0, sizeof(pvr));
	pvr.gp1 = 0x14802000;
	pvr.new_gp1 = 0x14802000;

	for (i = 0; i < 32; i++) {
		pvr.textures16_mask[i].base.settings.bpp = TEXTURE_16BPP;
		pvr.textures16_mask[i].is_mask = true;

		pvr.textures16[i].base.settings.bpp = TEXTURE_16BPP;
		pvr.textures8[i].base.settings.bpp = TEXTURE_8BPP;
		pvr.textures4[i].base.settings.bpp = TEXTURE_4BPP;
	}

	pvr_set_pal_format(PVR_PAL_ARGB1555);
	pvr_set_pal_entry(0, 0x0000);
	pvr_set_pal_entry(1, 0xffff);

	pvr.start_x = 0;
	pvr.start_y = 0;

	if (!WITH_24BPP) {
		pvr.fake_tex = pvr_mem_malloc(sizeof(fake_tex_data));
		pvr_txr_load(fake_tex_data, pvr.fake_tex,
			     sizeof(fake_tex_data));

		fake_tex_header.m3.txr_base = to_pvr_txr_ptr(pvr.fake_tex);
	}
}

int renderer_init(void)
{
	gpu.vram = aligned_alloc(32, 1024 * 1024);

	return 0;
}

void renderer_sync_ecmds(uint32_t *ecmds)
{
	int dummy;
	do_cmd_list(&ecmds[1], 6, &dummy, &dummy, &dummy);
}

static inline struct texture_page_4bpp *
to_texture_page_4bpp(struct texture_page *page)
{
	return container_of(page, struct texture_page_4bpp, base);
}

static inline struct texture_page_8bpp *
to_texture_page_8bpp(struct texture_page *page)
{
	return container_of(page, struct texture_page_8bpp, base);
}

static inline struct texture_page_16bpp *
to_texture_page_16bpp(struct texture_page *page)
{
	return container_of(page, struct texture_page_16bpp, base);
}

static void pvr_reap_textures(void)
{
	unsigned int i, list;

	pvr.reap_bank ^= 1;
	list = pvr.reap_bank;

	for (i = 0; i < pvr.to_reap[list]; i++)
		pvr_mem_free(pvr.reap_list[list][i]);

	pvr.to_reap[list] = 0;
}

void pvr_renderer_shutdown(void)
{
	pvr_reap_textures();
	pvr_reap_textures();
	if (!WITH_24BPP)
		pvr_mem_free(pvr.fake_tex);
}

void renderer_finish(void)
{
	free(gpu.vram);
}

static inline uint16_t bgr24_to_bgr15(uint32_t bgr)
{
	return ((bgr & 0xf80000) >> 9)
		| ((bgr & 0xf800) >> 6)
		| ((bgr & 0xf8) >> 3);
}

static inline uint16_t bgr_to_rgb(uint16_t bgr)
{
	return ((bgr & 0x7c00) >> 10)
		| ((bgr & 0x001f) << 10)
		| (bgr & 0x83e0);
}

static inline uint32_t bgr_to_rgb32(uint32_t bgr)
{
	return ((bgr & 0x7c007c00) >> 10)
		| ((bgr & 0x001f001f) << 10)
		| (bgr & 0x83e083e0);
}

static inline uint32_t min32(uint32_t a, uint32_t b)
{
	return a < b ? a : b;
}

static inline uint32_t max32(uint32_t a, uint32_t b)
{
	return a < b ? b : a;
}

static inline unsigned int clut_get_offset(uint16_t clut)
{
	return ((clut >> 6) & 0x1ff) * 2048 + (clut & 0x3f) * 32;
}

static uint32_t *pvr_ptr_get_sq_addr(pvr_ptr_t ptr)
{
	return (uint32_t *)(((uintptr_t)ptr & 0xffffff) | PVR_TA_TEX_MEM);
}

static inline uint16_t *clut_get_ptr(uint16_t clut)
{
	return &gpu.vram[clut_get_offset(clut) / 2];
}

__noinline
static bool load_palette(struct texture_page *page, unsigned int offset,
			 uint16_t clut, bool bpp4)
{
	bool has_tr = false;
	pvr_ptr_t palette_addr;
	unsigned int i, nb;
	uint16_t *palette;
	uint16_t pixel;

	SNAPCNT(7, 1);
	if (STUB_TEX)
		return false;
	uint64_t color;
	uint64_t *sq;

	if (likely(bpp4)) {
		palette_addr = page->vq->codebook4[offset].palette;
		nb = 16;
	} else {
		palette_addr = page->vq->codebook8[offset].palette;
		nb = 256;
	}

	sq = (uint64_t *)sq_lock(pvr_ptr_get_sq_addr(palette_addr));
	palette = clut_get_ptr(clut);

	for (i = 0; i < nb; i++) {
		pixel = palette[i];

		/* On PSX, bit 15 is used for semi-transparent blending.
		 * The transparent pixel is color-coded to value 0x0000.
		 * For native textures, bit 15 is the opaque/transparent bit.
		 * The mask texture will contain opaque non-semi-transparent
		 * pixels, while the regular texture will contain opaque pixels,
		 * semi-transparent or not. */
		if (pixel != 0x0000) {
			color = bgr_to_rgb(pixel);

			if (likely(!(clut & CLUT_IS_MASK)) || !(color & 0x8000))
				color |= 0x8000;
			else {
				color = 0;
				has_tr = true;
			}

			color |= color << 16;
			color |= color << 32;

			sq[i] = color;
		} else {
			sq[i] = 0;
			has_tr = true;
		}

		if ((i & 0x3) == 0x3)
			sq_flush(&sq[i]);
	}

	sq_unlock();

	return has_tr;
}

static inline bool counter_is_older(uint16_t current, uint16_t other)
{
	return (uint16_t)(pvr.inval_counter - current)
		> (uint16_t)(pvr.inval_counter - other);
}

static inline bool clut_is_used(struct texture_clut *clut)
{
	return !counter_is_older(clut->inval_counter,
				 pvr.inval_counter_at_start);
}

static inline unsigned int clut_get_texture_page(uint16_t clut)
{
	return ((clut & 0x4000) >> 10) | ((clut & 0x3f) >> 2);
}

/* VRAM WRITE LOG. A VRAM write marks its whole 64x256 page as changed, and
 * every CLUT stored in that page looked outdated: Tekken 3 writes VRAM every
 * frame and reloaded ~117 palettes per frame for it. The last INVAL_LOG write
 * rectangles are kept (one per pvr.inval_counter value), so a CLUT is only
 * outdated when a write since it was last checked covers its own words. */
#define INVAL_LOG 32
static struct inval_rect {
	uint16_t x0, y0, x1, y1;
} inval_log[INVAL_LOG];

static inline void inval_log_add(int x, int y, int x2, int y2)
{
	struct inval_rect *r = &inval_log[pvr.inval_counter % INVAL_LOG];

	if (x < 0 || y < 0 || x2 > 1024 || y2 > 512 || x2 <= x || y2 <= y) {
		/* wraps or odd: everything */
		x = 0; y = 0; x2 = 1024; y2 = 512;
	}
	*r = (struct inval_rect){ x, y, x2, y2 };
}

__noinline
static bool clut_rect_changed(struct texture_clut *clut, bool bpp4)
{
	unsigned int n = (uint16_t)(pvr.inval_counter - clut->checked), k;
	unsigned int cx = (clut->clut & 0x3f) * 16, cy = (clut->clut >> 6) & 0x1ff;
	unsigned int cw = bpp4 ? 16 : 256;

	if (n > INVAL_LOG || cx + cw > 1024)
		return true;

	for (k = 0; k < n; k++) {
		const struct inval_rect *r =
			&inval_log[(uint16_t)(pvr.inval_counter - k) % INVAL_LOG];

		if (cy >= r->y0 && cy < r->y1 && cx < r->x1 && cx + cw > r->x0)
			return true;
	}

	clut->checked = pvr.inval_counter;
	return false;
}

static inline bool clut_is_outdated(struct texture_clut *clut, bool bpp4)
{
	const struct texture_page *page;
	unsigned int page_offset, end;
	uint16_t clut_tmp;

	page_offset = clut_get_texture_page(clut->clut);
	page = &pvr.textures4[page_offset].base;

	if (unlikely(counter_is_older(clut->checked, page->inval_counter)))
		return clut_rect_changed(clut, bpp4);

	if (unlikely(!bpp4)) {
		clut_tmp = clut->clut;
		end = clut_get_texture_page(clut_tmp + 15);

		do {
			/* 64 half-words in a page, 16 half-words CLUT granularity */
			clut_tmp += 64 / 16;

			page_offset = clut_get_texture_page(clut_tmp);
			page = &pvr.textures4[page_offset].base;

			if (unlikely(counter_is_older(clut->checked,
						      page->inval_counter)))
				return clut_rect_changed(clut, bpp4);
		} while (page_offset != end);
	}

	return false;
}

/* CODEBOOK MEMO -- see PVR.md. find_texture_codebook() is a linear scan over
 * nb_cluts whose every step calls clut_is_outdated(), which for 8bpp walks up
 * to four texture pages. It runs once per textured polygon while the same
 * (page, clut) repeats ~37 times in a row.
 *
 * Safe because a HIT writes nothing: clut_is_outdated() and clut_is_used() are
 * pure functions of the inval counters, and only the palette-load path at the
 * bottom stores. poly_get_texture_page() is deliberately NOT memoized -- its
 * block_mask is UV-derived and maybe_update_texture() uploads missing blocks. */
/* 64 direct-mapped entries instead of one: Tekken 3 alternates CLUTs, so the
 * single memo missed on 39% of textured polygons (250 cycles each, frame 3).
 * An entry is valid for one pvr.inval_counter value and one cb_epoch. The slow
 * path can hand a slot to another CLUT (reuse when full), so every slot
 * (re)assignment drops the entries that point at that slot of that page. */
struct cb_entry {
	struct texture_page *page;
	uint16_t clut;
	uint16_t gen;
	uint16_t epoch;
	uint16_t codebook;	/* | CB_HAS_TR */
};
/* Hybrid rendering only: the palette has transparent pixels, so the polygon can't
 * go to the OP list. It is the sign bit because fast_tex.S tests it. */
#define CB_HAS_TR 0x8000
#define CB_CACHE_SIZE 256	/* fast_tex.S masks the hash with extu.b */
static struct cb_entry cb_cache[CB_CACHE_SIZE] HOT_DATA(2) __attribute__((aligned(32)));
_Static_assert(sizeof(cb_cache) == 0x1000 - 0x400, "hot_pad1, hot_pad3");
static uint16_t cb_epoch HOT_DATA(4) = 1;

/* fast_tex.S: what the last 4bpp polygon found, and the window that vertices are
 * tested against. Offsets are used there. */
struct ft_quick {
	int32_t x0, width, y0, height;	/* in packet coordinates */
	uint32_t key;			/* texpage << 16 | CLUT */
	struct texture_page *page;
	uint32_t codebook_offt;		/* bit 31: CB_HAS_TR */
	uint32_t voffset;
};
struct ft_quick ft_quick HOT_DATA(4) __attribute__((used, aligned(32))) = { .key = ~0u };

/* When a texture page, or a codebook, may no longer be what it was */
static inline void ft_quick_forget(void)
{
	/* bpp 3: never stored */
	ft_quick.key = ~0u;
}

static inline void cb_memo_flush(void)
{
	ft_quick_forget();
	cb_epoch++;
}

static inline struct cb_entry *cb_slot(const struct texture_page *page, uint16_t clut)
{
	/* fast_tex.S computes the same. Palettes sit side by side in VRAM, so the
	 * CLUT's x and y both have to reach all the bits. */
	return &cb_cache[(clut + (clut >> 2) + (clut >> 4) + ((uintptr_t)page >> 4))
			 & (CB_CACHE_SIZE - 1)];
}

static void cb_drop_slot(const struct texture_page *page, unsigned int codebook)
{
	unsigned int i;

	ft_quick_forget();

	for (i = 0; i < CB_CACHE_SIZE; i++)
		if (cb_cache[i].page == page && (cb_cache[i].codebook & ~CB_HAS_TR) == codebook)
			cb_cache[i].page = NULL;
}

static unsigned int
find_texture_codebook_slow(struct texture_page *page, uint16_t clut);

static inline unsigned int
find_texture_codebook(struct texture_page *page, uint16_t clut, bool *opaque)
{
	struct cb_entry *e = cb_slot(page, clut);
	unsigned int codebook;

	*opaque = true;
	if (STUB_TEX)
		return 0;

	if (likely(e->page == page && e->clut == clut
		   && e->gen == (uint16_t)pvr.inval_counter && e->epoch == cb_epoch)) {
		*opaque = !(e->codebook & CB_HAS_TR);
		return e->codebook & ~CB_HAS_TR;
	}

	codebook = find_texture_codebook_slow(page, clut);

	e->page = page;
	e->clut = clut;
	e->gen = pvr.inval_counter;
	e->epoch = cb_epoch;
	e->codebook = codebook;
	if (WITH_HYBRID_RENDERING && to_texture_page_4bpp(page)->clut[codebook].has_tr) {
		e->codebook |= CB_HAS_TR;
		*opaque = false;
	}

	return codebook;
}

__gpuhot
static unsigned int
find_texture_codebook_slow(struct texture_page *page, uint16_t clut)
{
	SNAPCNT(9, 1);
	struct texture_page_4bpp *page4 = to_texture_page_4bpp(page);
	bool bpp4 = page->settings.bpp == TEXTURE_4BPP;
	unsigned int codebooks = bpp4 ? NB_CODEBOOKS_4BPP : NB_CODEBOOKS_8BPP;
	unsigned int i;

	for (i = 0; i < page4->nb_cluts; i++) {
		if (likely(page4->clut[i].clut != clut))
			continue;

		pvr_printf("Found %s CLUT at offset %u\n",
			   (clut & CLUT_IS_MASK) ? "mask" : "normal", i);

		if (likely(!clut_is_outdated(&page4->clut[i], bpp4)))
			return i;

		/* We found the palette but it's outdated */

		if (!clut_is_used(&page4->clut[i])) {
			/* If the CLUT has not yet been used for the current
			 * frame, we can reuse it. */
			break;
		}

		/* Otherwise, we need to use another one. */
	}

	if (unlikely(i == codebooks)) {
		/* No space? Try to reuse the first CLUT that's not yet been
		 * used in the current frame */
		for (i = 0; i < codebooks; i++) {
			if (!clut_is_used(&page4->clut[i]))
				break;
		}

		if (unlikely(i == codebooks)) {
			/* All CLUTs used? This is really surprising.
			 * Let's trash everything and start again. */
			page4->nb_cluts = 1;
			i = 0;

			printf("All CLUTs used!\n");
		}
	} else if (i == page4->nb_cluts) {
		page4->nb_cluts++;
	}

	/* We didn't find the CLUT anywere - add it and load the palette */
	page4->clut[i].clut = clut;
	page4->clut[i].inval_counter = pvr.inval_counter;
	page4->clut[i].checked = pvr.inval_counter;
	cb_drop_slot(page, i);

	pvr_printf("Load CLUT 0x%04hx at offset %u\n", clut, i);

	page4->clut[i].has_tr = load_palette(page, i, clut, bpp4);

	return i;
}

static const void * texture_page_get_addr(unsigned int page_offset)
{
	unsigned int page_x = page_offset & 0xf, page_y = page_offset / 16;

	return &gpu.vram[page_x * 64 + page_y * 256 * 1024];
}

static void
load_block_16bpp(struct texture_page_16bpp *page,
		 uint32_t *sq, const uint16_t *src)
{
	uint32_t px, *src32 = (uint32_t *)src;
	unsigned int y, x;

	for (y = 0; y < 16; y++) {
		for (x = 0; x < 8; x++) {
			px = bgr_to_rgb32(src32[x]);

			if (likely(px >> 16)) {
				if (unlikely(page->is_mask))
					px ^= 0x80000000;
				else
					px |= 0x80000000;
			}

			if (likely((uint16_t)px)) {
				if (unlikely(page->is_mask))
					px ^= 0x8000;
				else
					px |= 0x8000;
			}

			sq[x] = px;
		}

		sq_flush(sq);
		sq += 128 / sizeof(*sq);
		src32 += 2048 / sizeof(*src32);
	}
}

static void load_block_8bpp(struct texture_page *page,
			    uint32_t *sq, const uint8_t *src)
{
	unsigned int y;

	for (y = 0; y < 16; y++) {
		copy32(sq, src);
		sq_flush(sq);

		src += 2048;
		sq += 128 / sizeof(*sq);
	}
}

static void load_block_4bpp(struct texture_page *page,
			    uint32_t *sq, const uint8_t *src)
{
	unsigned int y, x, i;
	uint8_t px1, px2;

	for (y = 0; y < 16; y++) {
		for (i = 0; i < 2; i++) {
			for (x = 0; x < 8; x++) {
				px1 = *src++;
				px2 = *src++;

				sq[x] = (uint32_t)(px1 & 0xf)
					| (uint32_t)(px1 >> 4) << 8
					| (uint32_t)(px2 & 0xf) << 16
					| (uint32_t)(px2 >> 4) << 24;
			}

			sq_flush(sq);
			sq += 32 / sizeof(*sq);
		}

		sq += 192 / sizeof(*sq);
		src += 2048 - 64 / 2;
	}
}

static void load_block(struct texture_page *page, unsigned int page_offset,
		       unsigned int x, unsigned int y, uint32_t *sq)
{
	const void *src = texture_page_get_addr(page_offset);

	src += y * 16 * 2048 + x * 32;

	if (likely(page->settings.bpp == TEXTURE_4BPP)) {
		sq += (y * 16 * 256 + x * 64) / sizeof(*sq);
		load_block_4bpp(page, sq, src);
	} else if (page->settings.bpp == TEXTURE_8BPP) {
		sq += (y * 16 * 128 + x * 32) / sizeof(*sq);
		load_block_8bpp(page, sq, src);
	} else {
		sq += (y * 16 * 128 + x * 32) / sizeof(*sq);
		load_block_16bpp(to_texture_page_16bpp(page), sq, src);
	}
}

__noinline
static void update_texture(struct texture_page *page,
			   unsigned int page_offset, uint64_t to_load)
{
	unsigned int idx;
	uint32_t *sq;
	pvr_ptr_t addr;

	SNAPCNT(8, 1);
	if (STUB_TEX) {
		page->block_mask |= to_load;
		return;
	}
	if (page->settings.bpp == TEXTURE_16BPP)
		addr = page->tex;
	else
		addr = page->vq->frame;

	sq = sq_lock(addr);

	for (idx = 0; idx < 64; idx++) {
		if (to_load & BITLL(idx)) {
			load_block(page, page_offset, idx % 4, idx / 4, sq);
			page->block_mask |= BITLL(idx);
		}
	}

	sq_unlock();
}

static void maybe_update_texture(struct texture_page *page,
				 unsigned int texpage_id, uint64_t block_mask)
{
	uint64_t to_load;

	to_load = ~page->block_mask & block_mask;
	page->inuse_mask |= block_mask;

	if (unlikely(to_load))
		update_texture(page, texpage_id, to_load);
}

static uint64_t
get_block_mask(uint16_t umin, uint16_t umax, uint16_t vmin, uint16_t vmax)
{
	uint64_t mask = 0, mask_horiz = 0;
	uint16_t u, v;

	/* 4x16 sub-blocks */

	for (u = umin & -64; u < umax; u += 64)
		mask_horiz |= BIT(u / 64);

	for (v = vmin & -16; v < vmax; v += 16)
		mask |= mask_horiz << (v / 4);

	return mask;
}

static inline unsigned int poly_get_vertex_count(const struct poly *poly)
{
	return (poly->flags & POLY_4VERTEX) ? 4 : 3;
}

static uint64_t poly_get_block_mask(const struct poly *poly)
{
	uint16_t u, v, umin = 0xffff, vmin = 0xffff, umax = 0, vmax = 0;
	unsigned int i;

	for (i = 0; i < poly_get_vertex_count(poly); i++) {
		u = poly->coords[i].u;
		v = poly->coords[i].v;

		if (u < umin)
			umin = u;
		if (u > umax)
			umax = u;
		if (v < vmin)
			vmin = v;
		if (v > vmax)
			vmax = v;
	}

	return get_block_mask(umin, umax, vmin, vmax);
}

static inline void poly_alloc_cache(struct poly *poly)
{
	dcache_alloc_line(poly);
	dcache_alloc_line((char *)poly + 32);
}

static inline void poly_prefetch(const struct poly *poly)
{
	dcache_pref_line(poly);
	dcache_pref_line((char *)poly + 32);
}

static inline void poly_discard(struct poly *poly)
{
	dcache_inval_line(poly);
	dcache_inval_line((char *)poly + 32);
}

static inline void poly_copy(struct poly *dst, const struct poly *src)
{
	copy32(dst, src);
	copy32((char *)dst + 32, (char *)src + 32);
}

static void pvr_reap_ptr(pvr_ptr_t tex)
{
	unsigned int idx = pvr.to_reap[pvr.reap_bank]++;
	pvr.reap_list[pvr.reap_bank][idx] = tex;
}

static void discard_texture_page(struct texture_page *page)
{
	pvr_reap_ptr(page->tex);
	page->tex = NULL;
	page->block_mask = 0;
	cb_memo_flush();
}

static void invalidate_texture(struct texture_page *page, uint64_t block_mask)
{
	page->block_mask &= ~block_mask;
	page->inval_counter = pvr.inval_counter;
}

static void invalidate_textures(unsigned int page_offset, uint64_t block_mask)
{
	invalidate_texture(&pvr.textures16[page_offset].base, block_mask);
	invalidate_texture(&pvr.textures16_mask[page_offset].base, block_mask);
	invalidate_texture(&pvr.textures8[page_offset].base, block_mask);
	invalidate_texture(&pvr.textures4[page_offset].base, block_mask);
}

static bool overlap_draw_area(uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1)
{
	return x0 < pvr.start_x + gpu.screen.hres
		&& y0 < pvr.start_y + gpu.screen.vres
		&& x1 > pvr.start_x
		&& y1 > pvr.start_y;
}

static void invalidate_texture_area(unsigned int page_offset,
				    uint16_t xmin, uint16_t xmax,
				    uint16_t ymin, uint16_t ymax,
				    bool invalidate_only)
{
	uint16_t umin, umax, vmin, vmax;
	uint64_t block_mask;
	struct poly poly;

	umin = xmin % 64;
	vmin = ymin % 256;
	umax = (xmax - 1) % 64;
	vmax = (ymax - 1) % 256;

	block_mask = get_block_mask(umin << 2, umax << 2, vmin, vmax);
	invalidate_textures(page_offset, block_mask);

	if (invalidate_only || !overlap_draw_area(xmin, ymin, xmax, ymax))
		return;

	pvr.textures16[page_offset].bgload_mask |= block_mask;
	pvr.has_bg = 1;

	/* The 16bpp texture has transparency, which we don't want here (as VRAM
	 * writes overwrite whatever was there before). Add a black square
	 * behind the textured one to make sure the transparent pixels end up
	 * black. */

	xmin -= pvr.start_x;
	xmax -= pvr.start_x;
	ymin -= pvr.start_y;
	ymax -= pvr.start_y;

	poly_alloc_cache(&poly);

	poly = (struct poly){
		.texpage_id = page_offset,
		.bpp = TEXTURE_16BPP,
		.blending_mode = BLENDING_MODE_NONE,
		.flags = POLY_TEXTURED | POLY_4VERTEX | POLY_FB | POLY_NOCLIP,
		.colors = { 0x0, 0x0, 0x0, 0x0 },
		.coords = {
			{ xmin, ymin, umin, vmin },
			{ xmax, ymin, umax + 1, vmin },
			{ xmin, ymax, umin, vmax + 1 },
			{ xmax, ymax, umax + 1, vmax + 1 },
		},
	};

	process_poly(&poly, true);
}

void invalidate_all_textures(void)
{
	unsigned int i;

	pvr.inval_counter++;
	ft_quick_forget();
	inval_log_add(0, 0, 1024, 512);

	for (i = 0; i < 32; i++)
		invalidate_textures(i, UINT64_MAX);

	pvr_reap_textures();

	SNAP_WAIT(pvr_wait_render_done());
	pvr_reap_textures();
}

__noinline
static void pvr_update_caches(int x, int y, int w, int h, bool invalidate_only)
{
	unsigned int x2, y2, dx, dy, page_offset;
	uint16_t xmin, xmax, ymin, ymax;

#if WITH_SH4_SNAPSHOT
	if (sh4snap_no_pvr)
		return;
#endif

	if (STUB_TEX || screen_bpp == 24)
		return;

	pvr.inval_counter++;
	ft_quick_forget();

	/* Compute bottom-right point coordinates */
	x2 = x + w;
	y2 = y + h;
	inval_log_add(x, y, x2, y2);

	for (dy = y & -256; dy < y2; dy += 256) {
		for (dx = x & -64; dx < x2; dx += 64) {
			/* Compute U/V and W/H coordinates of each
			 * page covered by the update coordinates.
			 * Note that the coordinates are in 16-bit
			 * words and not in pixels. */
			xmin = max32(dx, x);
			ymin = max32(dy, y);
			xmax = min32(dx + 64, x2);
			ymax = min32(dy + 256, y2);
			page_offset = ((dy & 511) >> 4) + ((dx & 1023) >> 6);

			invalidate_texture_area(page_offset,
						xmin, xmax, ymin, ymax,
						invalidate_only);
		}
	}

	pvr_printf("Update caches %dx%d -> %dx%d\n", x, y, x + w, y + h);
}

void renderer_update_caches(int x, int y, int w, int h, int state_changed)
{
	pvr_update_caches(x, y, w, h, false);
}

void renderer_sync(void)
{
}

void renderer_notify_res_change(void)
{
}

void renderer_notify_scanout_change(int x, int y)
{
	pvr.view_x = x;
	pvr.view_y = y;
}

void renderer_notify_update_lace(int updated)
{
}

void renderer_set_config(const struct rearmed_cbs *cbs)
{
}

static inline int16_t x_to_xoffset(int16_t x)
{
	return x + pvr.draw_offt_x;
}

static inline int16_t y_to_yoffset(int16_t y)
{
	return y + pvr.draw_offt_y;
}

static inline float get_zvalue(uint16_t zoffset)
{
	union fint32 {
		unsigned int vint;
		float vf;
	} fint32;

	/* Craft a floating-point value, using a higher exponent for the masked
	 * bits, and using a mantissa that increases by (1 << 8) for each poly
	 * rendered. This is done so because the PVR seems to discard the lower
	 * 8 bits of the Z value. */

	fint32.vint = (125 << 23) + ((unsigned int)zoffset << 8);

	return fint32.vf;
}

__noinline
static void pvr_add_clip(uint16_t zoffset)
{
	int16_t x1, x2, y1, y2;
	struct poly poly;

	if (screen_bpp == 24)
		return;

	SNAPCNT(11, 1);
	if (unlikely(pvr.nb_clips == ARRAY_SIZE(pvr.clips))) {
		printf("Too many clip areas\n");
	} else {
		x1 = (pvr.draw_x1 + gpu.screen.x) * screen_fw;
		y1 = (pvr.draw_y1 + gpu.screen.y) * screen_fh;
		x2 = (pvr.draw_x2 + gpu.screen.x) * screen_fw;
		y2 = (pvr.draw_y2 + gpu.screen.y) * screen_fh;

		if (x2 < x1)
			x2 = x1;
		if (y2 < y1)
			y2 = y1;
		if (x1 < 0)
			x1 = 0;
		if (y1 < 0)
			y1 = 0;
		if (x2 > SCREEN_WIDTH)
			x2 = SCREEN_WIDTH;
		if (y2 > SCREEN_HEIGHT)
			y2 = SCREEN_HEIGHT;

		pvr.clips[pvr.nb_clips++] = (struct clip_area){
			.x1 = x1,
			.x2 = x2,
			.y1 = y1,
			.y2 = y2,
			.zoffset = zoffset,
		};

		poly_alloc_cache(&poly);

		poly = (struct poly){
			.flags = POLY_TILECLIP,
			.coords[0] = { x1, y1, x2, y2 },
		};

		poly_enqueue(PVR_LIST_TR_POLY, &poly);
		poly_discard(&poly);
	}
}

__pvr
static void draw_prim(const pvr_poly_hdr_t *hdr,
		      const struct vertex_coords *coords,
		      uint16_t voffset, const uint32_t *color,
		      unsigned int nb, float z,
		      uint32_t oargb, uint16_t flags)
{
	bool textured = !PVR_UNTEX_ONLY && (flags & POLY_TEXTURED);
	bool modified = !(flags & POLY_NOCLIP);
	pvr_poly_hdr_t *sq_hdr;
	pvr_vertex_t *vert;
	pvr_vertex_part2_t *vert2;
	unsigned int i;
	bool warm;

	SNAPCNT(3, 1);
	SNAPCNT(5, nb);
	if (unlikely(hdr)) {
		SNAPCNT(4, 1);
		sq_hdr = pvr_dr_target();
		copy32(sq_hdr, hdr);
		pvr_dr_commit(sq_hdr);
	}

	/* Warm both store queues with the fields that do not vary over this
	 * primitive.  pvr_dr_target() alternates between two SQ buffers and
	 * their contents survive a commit, so z, oargb and the vertex
	 * command only have to be written once per queue rather than once
	 * per vertex - three stores of the eight in the loop below.
	 *
	 * Not done on the clip path: the second vertex goes through the same
	 * two queues and writes its own argb/oargb over these offsets, so
	 * there is nothing left to reuse. */
	warm = !(WITH_CLIPPING && textured && modified);
	if (!warm)
		SNAPCNT(6, nb);
	if (likely(warm)) {
		vert = pvr_dr_target();
		vert->flags = PVR_CMD_VERTEX;
		vert->z = z;
		vert->oargb = oargb;
		if (!textured)
			vert->argb1 = 0;

		vert = pvr_dr_target();
		vert->flags = PVR_CMD_VERTEX;
		vert->z = z;
		vert->oargb = oargb;
		if (!textured)
			vert->argb1 = 0;
	}

	for (i = 0; i < nb; i++) {
		register float fr0 asm("fr0") = (float)coords[i].x;
		register float fr1 asm("fr1") = (float)coords[i].y;
		register float fr2 asm("fr2") = (float)coords[i].u;
		register float fr3 asm("fr3") = (float)(coords[i].v + voffset);

		asm inline("ftrv xmtrx, fv0\n"
			   : "+f"(fr0), "+f"(fr1), "+f"(fr2), "+f"(fr3));

		vert = pvr_dr_target();

		if (unlikely(!warm)) {
			vert->flags = (i == nb - 1) ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
			vert->z = z;
			vert->oargb = oargb;
		} else if (unlikely(i == nb - 1)) {
			/* Only the last vertex differs from the warmed value. */
			vert->flags = PVR_CMD_VERTEX_EOL;
		}

		vert->argb = color[i];
		vert->x = fr0;
		vert->y = fr1;
		if (textured) {
			vert->u = fr2 + COORDS_U_OFFSET;
			vert->v = fr3 + COORDS_V_OFFSET;
		} else {
			vert->argb0 = color[i];
			if (unlikely(!warm))
				vert->argb1 = 0;
		}

		pvr_dr_commit(vert);

		if (!WITH_CLIPPING || unlikely(!textured || !modified))
			continue;

		vert2 = pvr_dr_target();

		vert2->u1 = fr2 + COORDS_U_OFFSET;
		vert2->v1 = fr3 + COORDS_V_OFFSET;
		vert2->argb = 0x0;
		vert2->oargb = 0x0;

		pvr_dr_commit(vert2);
	}
}

static void render_square(const struct square_fcoords *coords,
			  float z, float uoffset)
{
	pvr_vertex_t *vert;
	unsigned int i;

	for(i = 0; i < 4; i++) {
		vert = pvr_dr_target();
		*vert = (pvr_vertex_t){
			.flags = i == 3 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX,
			.x = coords->x[i],
			.y = coords->y[i],
			.z = z,
			.u = coords->u[i] + uoffset,
			.v = coords->v[i],
		};
		pvr_dr_commit(vert);
	}
}

static void pvr_render_fb(void)
{
	pvr_poly_hdr_t *sq_hdr;
	pvr_ptr_t frontbuf;
	float uoffset, z;
	bool hi_chip;
	struct pvr_poly_hdr_mode3 m3;

	__builtin_prefetch(&fake_tex_header);

	z = get_zvalue(0);
	frontbuf = pvr_get_front_buffer();
	hi_chip = (uint32_t)frontbuf & PVR_RAM_SIZE;
	m3 = (struct pvr_poly_hdr_mode3){
		.txr_base = to_pvr_txr_ptr(frontbuf),
		.x32stride = true,
		.nontwiddled = true,
		.pixel_mode = PVR_PIXEL_MODE_RGB565,
	};

	__builtin_prefetch(&frontbuf_step1_header);
	sq_hdr = pvr_dr_target();
	copy32(sq_hdr, &fake_tex_header);
	pvr_dr_commit(sq_hdr);

	render_square(&fb_render_coords_mask, z, 0.0f);

	__builtin_prefetch(&frontbuf_step2_header);

	sq_hdr = pvr_dr_target();
	copy32(sq_hdr, &frontbuf_step1_header);
	sq_hdr->m3 = m3;
	pvr_dr_commit(sq_hdr);

	uoffset = hi_chip ? 2.0f / 1024.0f : 0.0f;
	z = get_zvalue(1);

	render_square(&fb_fcoords_left, z, uoffset);
	render_square(&fb_fcoords_right, z, uoffset);

	sq_hdr = pvr_dr_target();
	copy32(sq_hdr, &frontbuf_step2_header);
	sq_hdr->m3 = m3;
	pvr_dr_commit(sq_hdr);

	z = get_zvalue(2);
	uoffset = hi_chip ? 1.0f / 1024.0f : -1.0f / 1024.0f;
	render_square(&fb_fcoords_left, z, uoffset);
	render_square(&fb_fcoords_right, z, uoffset);
}

static inline uint16_t get_voffset(enum texture_bpp bpp, uint8_t codebook)
{
	if (likely(bpp == TEXTURE_4BPP))
		return NB_CODEBOOKS_4BPP - 1 - codebook;

	if (bpp == TEXTURE_8BPP)
		return (NB_CODEBOOKS_8BPP - 1 - codebook) * 16;

	return 0;
}

static void pvr_maybe_free_page(struct texture_page *page)
{
	if (page->tex && !page->inuse_mask && !page->old_inuse_mask) {
		pvr_mem_free(page->tex);
		page->tex = NULL;
		cb_memo_flush();
	}
}

static void pvr_free_unused_pages(void)
{
	unsigned int i;

	for (i = 0; i < 32; i++) {
		pvr_maybe_free_page(&pvr.textures4[i].base);
		pvr_maybe_free_page(&pvr.textures8[i].base);
		pvr_maybe_free_page(&pvr.textures16[i].base);
		pvr_maybe_free_page(&pvr.textures16_mask[i].base);
	}
}

static inline struct texture_page *
poly_get_texture_page(const struct poly *poly)
{
	struct texture_page *page;
	struct texture_page_8bpp *page8;
	struct texture_page_4bpp *page4;
	uint64_t locked_mask;
	uint64_t block_mask;
	static const size_t texpage_size[] = {
		[TEXTURE_4BPP] = sizeof(*page->vq) + 256 * 256,
		[TEXTURE_8BPP] = sizeof(*page->vq) + 128 * 256,
		[TEXTURE_16BPP] = 64 * 256 * 2,
	};

	if (likely(poly->bpp == TEXTURE_4BPP))
		page = &pvr.textures4[poly->texpage_id].base;
	else if (poly->bpp == TEXTURE_8BPP)
		page = &pvr.textures8[poly->texpage_id].base;
	else if (poly->clut & CLUT_IS_MASK)
		page = &pvr.textures16_mask[poly->texpage_id].base;
	else
		page = &pvr.textures16[poly->texpage_id].base;

	block_mask = poly_get_block_mask(poly);

	if (likely(page->tex)) {
		locked_mask = (page->inuse_mask | page->old_inuse_mask)
			& ~page->block_mask;

		if (unlikely(locked_mask & block_mask)) {
			/* We want to draw from blocks that are already in use,
			 * but has been invalidated. This is not possible, so we
			 * have to create a new texture page now. */
			discard_texture_page(page);
		}
	}

	if (unlikely(!page->tex)) {
		/* Texture page not loaded */

		page->tex = pvr_mem_malloc(texpage_size[poly->bpp]);
		if (unlikely(!page->tex)) {
			pvr_free_unused_pages();
			page->tex = pvr_mem_malloc(texpage_size[poly->bpp]);
		}

		if (likely(poly->bpp == TEXTURE_4BPP)) {
			page4 = to_texture_page_4bpp(page);
			page4->nb_cluts = 0;
		} else if (poly->bpp == TEXTURE_8BPP) {
			page8 = to_texture_page_8bpp(page);
			page8->nb_cluts = 0;
		}

		/* Init the base fields */
		page->block_mask = 0;
		page->inuse_mask = 0;
		page->old_inuse_mask = 0;
		cb_memo_flush();
	}

	if (unlikely(poly->flags & POLY_FB))
		to_texture_page_16bpp(page)->bgload_mask |= block_mask;
	else
		maybe_update_texture(page, poly->texpage_id, block_mask);

	return page;
}

static pvr_poly_hdr_t poly_textured HOT_DATA(4) = {
	.m0 = {
		.hdr_type = PVR_HDR_POLY,
		.list_type = PVR_LIST_TR_POLY,
		.auto_strip_len = true,
		.txr_en = true,
		.gouraud = true,
	},
	.m1 = {
		.txr_en = true,
		.culling = PVR_CULLING_SMALL,
		.depth_cmp = PVR_DEPTHCMP_GEQUAL,
	},
	.m2 = {
		.v_size = PVR_UV_SIZE_1024,
		.u_size = PVR_UV_SIZE_1024,
		.shading = PVR_TXRENV_MODULATE,
		.filter_mode = FILTER_MODE,
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_INVSRCALPHA,
		.blend_src = PVR_BLEND_SRCALPHA,
	},
	.m3 = {
		.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
	},
	.modifier.m2 = {
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ONE,
		.blend_src = PVR_BLEND_ONE,
		.shading = PVR_TXRENV_MODULATE,
		.alpha = true,
	},
	.modifier.m3 = {
		.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
	},
};

static pvr_poly_hdr_t poly_nontextured = {
	.m0 = {
		.hdr_type = PVR_HDR_POLY,
		.list_type = PVR_LIST_TR_POLY,
		.auto_strip_len = true,
		.gouraud = true,
	},
	.m1 = {
		.culling = PVR_CULLING_SMALL,
		.depth_cmp = PVR_DEPTHCMP_GEQUAL,
	},
	.m2 = {
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ZERO,
		.blend_src = PVR_BLEND_ONE,
	},
	.modifier.m2 = {
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ONE,
		.blend_src = PVR_BLEND_ONE,
		.alpha = true,
	},
};

static pvr_poly_hdr_t poly_set_mask = {
	.m0 = {
		.hdr_type = PVR_HDR_POLY,
		.list_type = PVR_LIST_TR_POLY,
		.auto_strip_len = true,
	},
	.m1 = {
		.culling = PVR_CULLING_SMALL,
		.depth_cmp = PVR_DEPTHCMP_GEQUAL,
	},
	.m2 = {
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_INVDESTCOLOR,
		.blend_src = PVR_BLEND_ZERO,
	},
};

static pvr_poly_hdr_t poly_dummy = {
	.m0 = {
		.hdr_type = PVR_HDR_POLY,
		.list_type = PVR_LIST_TR_POLY,
		.auto_strip_len = true,
	},
	.m1 = {
		.culling = PVR_CULLING_SMALL,
		.depth_cmp = PVR_DEPTHCMP_NEVER,
	},
	.m2 = {
		.fog_type = PVR_FOG_DISABLE,
		.blend_dst = PVR_BLEND_ONE,
		.blend_src = PVR_BLEND_ZERO,
	},
};

__noinline
static void pvr_avoid_tile_clip_glitch(void)
{
	pvr_poly_hdr_t *sq_hdr;
	pvr_vertex_t *vert;
	unsigned int i;
	pvr_poly_hdr_cmd_t m0 = poly_dummy.m0;

	/* Changing the tile clipping area causes the poly submitted previously
	 * to render incorrectly. Avoid graphical glitches by submitting a dummy
	 * invisible polygon before changing the clipping settings.
	 * One is not enough: the KallistiOS Handbook (2.4.9.1, GFX-ERR-018) asks
	 * for more than one. */

	/* This is also needed when switching between polygons with different
	 * values for m0.clip_mode. */
	if (likely(!(pvr.old_flags & POLY_NOCLIP)))
		m0.clip_mode = PVR_USERCLIP_INSIDE;

	sq_hdr = pvr_dr_target();
	copy32(sq_hdr, &poly_dummy);
	sq_hdr->m0 = m0;
	pvr_dr_commit(sq_hdr);

	for (i = 0; i < 2 * 3; i++) {
		vert = pvr_dr_target();
		vert->flags = (i % 3 == 2) ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
		pvr_dr_commit(vert);
	}
}

static void pvr_tile_clip(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
	pvr_poly_hdr_t *sq_hdr;

	sq_hdr = pvr_dr_target();

	sq_hdr->m0 = (pvr_poly_hdr_cmd_t){
		.hdr_type = PVR_HDR_USERCLIP,
	};
	sq_hdr->start_x = x1 / 32;
	sq_hdr->start_y = y1 / 32;
	sq_hdr->end_x = (x2 - 1) / 32;
	sq_hdr->end_y = (y2 - 1) / 32;
	pvr_dr_commit(sq_hdr);
}

__noinline
static void poly_do_tile_clip(const struct poly *poly)
{
	pvr_avoid_tile_clip_glitch();

	pvr_tile_clip(poly->coords[0].x, poly->coords[0].y,
		      poly->coords[0].u, poly->coords[0].v);
}

__noinline
static void poly_draw_check_mask(pvr_poly_hdr_t *hdr,
				 const struct vertex_coords *coords,
				 uint16_t voffset, const uint32_t *colors,
				 unsigned int nb, uint16_t zoffset,
				 uint16_t flags)
{
	uint32_t colors_alt[4];
	unsigned int i;
	float z;

	/* We need to render the source texture's pixels conditionally, depending on
	 * both the source alpha and the destination alpha (which encodes for the
	 * sticky bit). Since there is no way to do this directly, we render a black
	 * image of the source texture onto the non-sticky bits, and then perform a
	 * regular additive blending on top.
	 */
	for (i = 0; i < nb; i++)
		colors_alt[i] = 0xffffff;

	/* Invert background pixels */
	hdr->m2.blend_src = PVR_BLEND_INVDESTCOLOR;
	hdr->m2.blend_dst = PVR_BLEND_ZERO;
	hdr->m0.txr_en = hdr->m1.txr_en = false;
	z = get_zvalue(zoffset);
	draw_prim(hdr, coords, voffset, colors_alt,
		  nb, z, 0, flags & ~POLY_TEXTURED);

	/* Create a mask of the source texture into the second accumulator.
	 * Opaque pixels are 0xffffffff, transparent pixels are 0x00ffffff. */
	hdr->m2.shading = PVR_TXRENV_REPLACE;
	hdr->m2.blend_src = PVR_BLEND_ONE;
	hdr->m2.blend_dst = PVR_BLEND_ZERO;
	hdr->m0.txr_en = hdr->m1.txr_en = true;
	hdr->m2.blend_dst_acc2 = true;
	hdr->m0.oargb_en = true;
	z = get_zvalue(zoffset + 1);
	draw_prim(hdr, coords, voffset, colors_alt,
		  nb, z, 0xffffff, flags);

	/* Modify the mask so that opaque pixels are 0x00ffffff, transparent pixels
	 * are 0x00000000 */
	hdr->m2.blend_src = PVR_BLEND_DESTALPHA;
	hdr->m2.blend_dst = PVR_BLEND_ZERO;
	hdr->m0.txr_en = hdr->m1.txr_en = false;
	hdr->m2.blend_dst_acc2 = true;
	hdr->m0.oargb_en = false;
	hdr->m2.alpha = true;
	z = get_zvalue(zoffset + 2);
	draw_prim(hdr, coords, voffset, colors_alt,
		  nb, z, 0, flags & ~POLY_TEXTURED);

	/* Add mask to inverted background, without overwriting the sticky bits */
	hdr->m2.shading = PVR_TXRENV_REPLACE;
	hdr->m2.blend_src = PVR_BLEND_INVDESTALPHA;
	hdr->m2.blend_dst = PVR_BLEND_ONE;
	hdr->m2.blend_src_acc2 = true;
	hdr->m2.blend_dst_acc2 = false;
	hdr->m2.alpha = false;
	z = get_zvalue(zoffset + 3);
	draw_prim(hdr, coords, voffset, colors_alt,
		  nb, z, 0, flags & ~POLY_TEXTURED);

	/* Invert background pixels once again */
	hdr->m2.blend_src = PVR_BLEND_INVDESTCOLOR;
	hdr->m2.blend_dst = PVR_BLEND_ZERO;
	hdr->m0.txr_en = hdr->m1.txr_en = false;
	hdr->m2.blend_src_acc2 = false;
	hdr->m2.blend_dst_acc2 = false;
	z = get_zvalue(zoffset + 4);
	draw_prim(hdr, coords, voffset, colors_alt,
		  nb, z, 0, flags & ~POLY_TEXTURED);

	/* Finally, render the texture using additive blending without overwriting
	 * the sticky bits */
	hdr->m2.shading = PVR_TXRENV_MODULATE;
	hdr->m2.blend_src = PVR_BLEND_DESTALPHA;
	hdr->m2.blend_dst = PVR_BLEND_ONE;
	hdr->m0.txr_en = hdr->m1.txr_en = true;
	z = get_zvalue(zoffset + 5);
	draw_prim(hdr, coords, voffset, colors, nb, z, 0, flags);
}

__pvr
static void poly_draw_now(const struct poly *poly)
{
	unsigned int i, nb = poly_get_vertex_count(poly);
	const struct vertex_coords *coords = poly->coords;
	const uint32_t *colors = poly->colors;
	uint32_t colors_alt[4];

	SNAPCNT(2, 1);
	uint16_t flags = poly->flags;
	bool textured = !PVR_UNTEX_ONLY && (poly->flags & POLY_TEXTURED);
	bool bright = poly->flags & POLY_BRIGHT;
	bool set_mask = !PVR_UNTEX_ONLY && (poly->flags & POLY_SET_MASK);
	bool check_mask = !PVR_UNTEX_ONLY && (poly->flags & POLY_CHECK_MASK);
	uint16_t voffset = 0, zoffset = poly->zoffset;
	pvr_poly_hdr_t hdr, *poly_hdr;
	pvr_ptr_t tex = NULL;
	float z;

	if (WITH_CLIPPING && unlikely(poly->flags & POLY_TILECLIP)) {
		/* We'll send a new header, so the next poly can't reuse the
		 * previous one */
		pvr.old_blending_is_none = false;

		poly_do_tile_clip(poly);
		return;
	}

	if (textured) {
		voffset = poly->voffset;
		tex = poly->tex;
		poly_hdr = &poly_textured;
	} else if (unlikely(set_mask)) {
		poly_hdr = &poly_set_mask;
	} else {
		poly_hdr = &poly_nontextured;
	}

	__builtin_prefetch(poly_hdr);

	z = get_zvalue(zoffset);

	if (likely(poly->blending_mode == BLENDING_MODE_NONE
		   && pvr.old_blending_is_none
		   && pvr.old_flags == flags
		   && (!textured || !check_mask)
		   && tex == pvr.old_tex)) {
		draw_prim(NULL, coords, voffset, colors, nb, z, 0, flags);
		return;
	}

	if (WITH_CLIPPING && unlikely((pvr.old_flags ^ flags) & POLY_NOCLIP))
		pvr_avoid_tile_clip_glitch();

	pvr.old_blending_is_none = poly->blending_mode == BLENDING_MODE_NONE;
	pvr.old_flags = flags;
	pvr.old_tex = tex;

	copy32(&hdr, poly_hdr);

	if (WITH_CLIPPING && likely(!(poly->flags & POLY_NOCLIP))) {
		hdr.m0.modifier_en = true;
		hdr.m0.mod_normal = true;
		hdr.m0.clip_mode = PVR_USERCLIP_INSIDE;
	}

	if (unlikely(set_mask)) {
		for (i = 0; i < nb; i++)
			colors_alt[i] = 0x0;

		colors = colors_alt;

		draw_prim(&hdr, coords, voffset, colors, nb, z, 0, flags);
		return;
	}

	if (textured) {
		hdr.m3 = (struct pvr_poly_hdr_mode3){
			.txr_base = to_pvr_txr_ptr(tex),
			.nontwiddled = true,
			.vq_en = poly->bpp != TEXTURE_16BPP,
			.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
		};

		if (unlikely(poly->bpp != TEXTURE_4BPP)) {
			if (poly->bpp == TEXTURE_16BPP)
				hdr.m2.u_size = PVR_UV_SIZE_64;
			else
				hdr.m2.u_size = PVR_UV_SIZE_512;
		}
	}

	/* Untextured-only mode draws everything opaque: the blending modes
	 * below are four more code paths through this section and the point of
	 * the exercise is to make the section small. */
	if (PVR_UNTEX_ONLY) {
		draw_prim(&hdr, coords, voffset, colors, nb, z, 0, flags);
		return;
	}

	switch (poly->blending_mode) {
	case BLENDING_MODE_NONE:
		if (unlikely(poly->flags & POLY_FB)) {
			hdr.m2.shading = PVR_TXRENV_DECAL;
		} else if (unlikely(check_mask)) {
			if (textured) {
				poly_draw_check_mask(&hdr, coords, voffset, colors,
						     nb, zoffset, flags);
				break;
			} else {
				hdr.m2.blend_src = PVR_BLEND_DESTALPHA;
				hdr.m2.blend_dst = PVR_BLEND_INVDESTALPHA;
			}
		}

		draw_prim(&hdr, coords, voffset, colors, nb, z, 0, flags);
		break;

	case BLENDING_MODE_QUARTER:
		/* B + F/4 blending.
		 * This is a regular additive blending with the foreground color
		 * values divided by 4. */

		if (bright) {
			/* Use F/2 instead of F/4 if we need brighter colors. */
			for (i = 0; i < nb; i++)
				colors_alt[i] = (colors[i] & 0xfefefe) >> 1;
		} else {
			for (i = 0; i < nb; i++)
				colors_alt[i] = (colors[i] & 0xfcfcfc) >> 2;
		}

		/* Regular additive blending */
		if (unlikely(check_mask))
			hdr.m2.blend_src = PVR_BLEND_DESTALPHA;
		hdr.m2.blend_dst = PVR_BLEND_ONE;

		draw_prim(&hdr, coords, voffset, colors_alt, nb, z, 0, flags);

		break;

	case BLENDING_MODE_ADD:
		/* B + F blending. */

		/* The source alpha is set for opaque pixels.
		 * The destination alpha is set for transparent or
		 * semi-transparent pixels. */
		if (unlikely(check_mask))
			hdr.m2.blend_src = PVR_BLEND_DESTALPHA;
		else
			hdr.m2.blend_src = PVR_BLEND_ONE;
		hdr.m2.blend_dst = PVR_BLEND_ONE;

		draw_prim(&hdr, coords, voffset, colors, nb, z, 0, flags);

		if (bright) {
			z = get_zvalue(zoffset + 1);

			/* Make the source texture twice as bright by adding it
			 * again. */
			draw_prim(NULL, coords, voffset, colors, nb, z, 0, flags);
		}

		break;

	case BLENDING_MODE_SUB:
		/* B - F blending.
		 * B - F is equivalent to ~(~B + F).
		 * So basically, we flip all bits of the background, then do
		 * regular additive blending, then flip the bits once again.
		 * Bit-flipping can be done by rendering a white polygon
		 * with the given parameters:
		 * - src blend coeff: inverse destination color
		 * - dst blend coeff: 0 */

		for (i = 0; i < nb; i++)
			colors_alt[i] = 0xffffff;

		hdr.m2.blend_src = PVR_BLEND_INVDESTCOLOR;
		hdr.m2.blend_dst = PVR_BLEND_ZERO;
		hdr.m0.txr_en = hdr.m1.txr_en = false;

		draw_prim(&hdr, coords, voffset, colors_alt,
			  nb, z, 0, flags & ~POLY_TEXTURED);

		hdr.m2.alpha = true;
		if (unlikely(check_mask))
			hdr.m2.blend_src = PVR_BLEND_INVDESTALPHA;
		else
			hdr.m2.blend_src = PVR_BLEND_ONE;
		hdr.m2.blend_dst = PVR_BLEND_ONE;
		hdr.m0.txr_en = hdr.m1.txr_en = textured;
		z = get_zvalue(zoffset + 1);

		draw_prim(&hdr, coords, voffset, colors, nb, z, 0, flags);

		if (bright) {
			z = get_zvalue(zoffset + 2);

			/* Make the source texture twice as bright by adding it
			 * again */
			draw_prim(NULL, coords, voffset, colors, nb, z, 0, flags);
		}

		hdr.m2.alpha = false;
		hdr.m2.blend_src = PVR_BLEND_INVDESTCOLOR;
		hdr.m2.blend_dst = PVR_BLEND_ZERO;
		hdr.m0.txr_en = hdr.m1.txr_en = false;
		z = get_zvalue(zoffset + 3);

		draw_prim(&hdr, coords, voffset, colors_alt,
			  nb, z, 0, flags & ~POLY_TEXTURED);
		break;

	case BLENDING_MODE_HALF:
		/* B/2 + F/2 blending.
		 * The F/2 part is done by dividing the input color values.
		 * B/2 has to be done conditionally based on the source
		 * alpha value. This is done in three steps, described below. */

		/* Step 1: render a solid grey polygon (color #FF808080 and use
		 * the following blending settings:
		 * - src blend coeff: destination color
		 * - dst blend coeff: 0
		 * This will unconditionally divide all of the background colors
		 * by 2, except for the alpha. */

		if (textured) {
			for (i = 0; i < nb; i++)
				colors_alt[i] = 0x000000;

			hdr.m0.oargb_en = true;
			hdr.m2.blend_dst = PVR_BLEND_ZERO;
			hdr.m2.blend_dst_acc2 = true;
			hdr.m2.shading = PVR_TXRENV_MODULATE;
			hdr.modifier.m2.blend_dst = PVR_BLEND_ZERO;
			hdr.modifier.m2.blend_src = PVR_BLEND_ZERO;
			hdr.modifier.m2.blend_dst_acc2 = true;

			draw_prim(&hdr, coords, voffset, colors_alt,
				  nb, z, 0x00808080, flags);

			/* Now, opaque pixels will be 0xff808080 in the second
			 * accumulation buffer, and transparent pixels will be
			 * 0x00000000. */

			hdr.m0.oargb_en = false;
			hdr.m2.blend_src = PVR_BLEND_DESTCOLOR;
			hdr.m2.blend_src_acc2 = true;
			hdr.m2.blend_dst = PVR_BLEND_INVSRCALPHA;
			hdr.m2.blend_dst_acc2 = false;
			hdr.m2.shading = PVR_TXRENV_REPLACE;
			hdr.modifier.m2.blend_dst = PVR_BLEND_ONE;
			hdr.modifier.m2.blend_src_acc2 = true;
			hdr.modifier.m2.blend_dst_acc2 = false;
			z = get_zvalue(zoffset + 1);

			draw_prim(&hdr, coords, voffset, colors_alt,
				  nb, z, 0, flags);

			hdr.m2.blend_src_acc2 = false;
			hdr.modifier.m2.blend_src_acc2 = false;
			hdr.modifier.m2.blend_src = PVR_BLEND_ONE;
		} else {
			for (i = 0; i < nb; i++)
				colors_alt[i] = 0x808080;

			hdr.m2.blend_src = PVR_BLEND_DESTCOLOR;
			hdr.m2.blend_dst = PVR_BLEND_ZERO;

			draw_prim(&hdr, coords, voffset, colors_alt,
				  nb, z, 0, flags);
		}

		if (unlikely(check_mask)) {
			for (i = 0; !textured && i < nb; i++)
				colors_alt[i] = 0xffffff;

			/* Some sticky pixels may have been incorrectly halved...
			 * Restore them using additive blending. */
			hdr.m2.blend_src = PVR_BLEND_DESTCOLOR;
			hdr.m2.blend_dst = PVR_BLEND_INVDESTALPHA;

			z = get_zvalue(zoffset + 2);
			draw_prim(&hdr, coords, voffset, colors_alt,
				  nb, z, 0, flags);
		}

		hdr.m2.shading = PVR_TXRENV_MODULATE;

		if (bright) {
			/* Use F instead of F/2 if we need brighter colors. */
		} else {
			for (i = 0; i < nb; i++)
				colors_alt[i] = (colors[i] & 0xfefefe) >> 1;

			colors = colors_alt;
		}

		/* Step 2: Render the polygon normally, with additive
		 * blending. */
		if (unlikely(check_mask))
			hdr.m2.blend_src = PVR_BLEND_DESTALPHA;
		else
			hdr.m2.blend_src = PVR_BLEND_ONE;
		hdr.m2.blend_dst = PVR_BLEND_ONE;
		hdr.m0.txr_en = hdr.m1.txr_en = textured;
		z = get_zvalue(zoffset + 3);

		draw_prim(&hdr, coords, voffset, colors, nb, z, 0, flags);
		break;
	}
}

static void pvr_load_bg(void)
{
	struct texture_page_16bpp *page16;
	unsigned int i;

	for (i = 0; i < 32; i++) {
		page16 = &pvr.textures16[i];

		if (!page16->bgload_mask)
			continue;

		maybe_update_texture(&page16->base, i, page16->bgload_mask);
		page16->bgload_mask = 0;
	}
}

static pvr_poly_hdr_t poly_textured8 __attribute__((aligned(32)));
static pvr_poly_hdr_t poly_textured_pt[2] __attribute__((aligned(32)));
static pvr_poly_hdr_t poly_textured_add[2] __attribute__((aligned(32)));

static void pvr_set_list(pvr_list_t list)
{
	pvr.old_blending_is_none = false;

	pvr_list_begin(list);

	if (WITH_HYBRID_RENDERING) {
		poly_textured.m0.list_type = list;
		poly_textured8.m0.list_type = list;
		poly_nontextured.m0.list_type = list;
		poly_dummy.m0.list_type = list;

		/* OP polys have nothing to blend with */
		poly_textured.m2.blend_src = list == PVR_LIST_OP_POLY
			? PVR_BLEND_ONE : PVR_BLEND_SRCALPHA;
		poly_textured.m2.blend_dst = list == PVR_LIST_OP_POLY
			? PVR_BLEND_ZERO : PVR_BLEND_INVSRCALPHA;
		poly_textured8.m2.blend_src = poly_textured.m2.blend_src;
		poly_textured8.m2.blend_dst = poly_textured.m2.blend_dst;
	}
}

static void pvr_reset_tile_clip(void)
{
	if (WITH_CLIPPING)
		pvr_tile_clip(0.0f, 0.0f, (float)SCREEN_WIDTH, (float)SCREEN_HEIGHT);
}

__noinline
static void pvr_start_scene(pvr_list_t list)
{
	SNAP_WAIT(pvr_wait_ready());
	pvr_reap_textures();

	pvr_scene_begin();
	pvr_set_list(list);

	pvr.new_frame = 0;

	if (WITH_CLIPPING) {
		pvr_add_clip(3);
		pvr_reset_tile_clip();
	}
}

__pvr
static void poly_enqueue(pvr_list_t list, const struct poly *poly)
{
	SNAPCNT(list == PVR_LIST_PT_POLY ? 12 : 13, 1);
	if (!WITH_HYBRID_RENDERING) {
		if (unlikely(pvr.new_frame))
			pvr_start_scene(list);

		poly_draw_now(poly);
		return;
	}

	if (unlikely(pvr.new_frame && list != PVR_LIST_TR_POLY))
		pvr_start_scene(PVR_LIST_OP_POLY);

	if (likely(list == PVR_LIST_OP_POLY))
		poly_draw_now(poly);
	else if (unlikely(pvr.polybuf_cnt_start == pvr.polybuf_cnt_end))
		printf("Poly buffer overflow\n");
	else if (list == PVR_LIST_TR_POLY)
		poly_copy(&polybuf[--pvr.polybuf_cnt_end], poly);
	else
		poly_copy(&polybuf[pvr.polybuf_cnt_start++], poly);
}

/* PT polys */
static void polybuf_render_from_start(void)
{
	unsigned int i;

	poly_prefetch(&polybuf[0]);

	for (i = 0; i < pvr.polybuf_cnt_start; i++) {
		poly_prefetch(&polybuf[i + 1]);

		poly_draw_now(&polybuf[i]);
		poly_discard(&polybuf[i]);
	}

	pvr.polybuf_cnt_start = 0;
}

/* Send finished lines to the TA, and drop them from the cache without a write-back.
 * One line is being fetched while the one before it is sent.
 * volatile: the compiler can't see that the store queues go somewhere. */
__noinline
static void ta_data_copy(struct pt_line *line, unsigned int nb)
{
	struct pt_line *next = line + 1, *end = line + nb, *done;
	uint32_t sq = pvr_dr_addr;

	if (!nb)
		return;

	pvr_dr_addr = sq ^ ((nb & 1) << 5);

	dcache_pref_line(line);
	if (nb > 1)
		dcache_pref_line(next);

	__asm__ __volatile__(
		"fschg\n"
	"1:\n\t"
		"add	#32, %[next]\n\t"
		"cmp/hs	%[end], %[next]\n\t"
		"bt	2f\n\t"
		"pref	@%[next]\n"
	"2:\n\t"
		"mov	%[line], %[done]\n\t"
		"fmov.d	@%[line]+, dr0\n\t"
		"xor	%[flip], %[sq]\n\t"
		"fmov.d	@%[line]+, dr2\n\t"
		"add	#32, %[sq]\n\t"
		"fmov.d	@%[line]+, dr4\n\t"
		"dt	%[nb]\n\t"
		"fmov.d	@%[line]+, dr6\n\t"
		"fmov.d	dr6, @-%[sq]\n\t"
		"ocbi	@%[done]\n\t"
		"fmov.d	dr4, @-%[sq]\n\t"
		"fmov.d	dr2, @-%[sq]\n\t"
		"fmov.d	dr0, @-%[sq]\n\t"
		"bf/s	1b\n\t"
		"pref	@%[sq]\n\t"
		"fschg"
		: [line] "+r"(line), [next] "+r"(next), [nb] "+r"(nb), [sq] "+r"(sq),
		  [done] "=&r"(done), "+m"(*(struct pt_line (*)[])line)
		: [end] "r"(end), [flip] "r"(32)
		: "fr0", "fr1", "fr2", "fr3", "fr4", "fr5", "fr6", "fr7", "t");
}

/* POLY_TA_DATA: colors[0] is the index in pt_buf, colors[1] the line count */
static void ta_data_draw(const struct poly *poly)
{
	if (WITH_CLIPPING && unlikely(!(pvr.old_flags & POLY_NOCLIP)))
		pvr_avoid_tile_clip_glitch();

	/* The next poly can't reuse this header */
	pvr.old_blending_is_none = false;
	pvr.old_flags = POLY_NOCLIP;

	ta_data_copy(&pt_buf[poly->colors[0]], poly->colors[1]);
}

/* TR polys, in the order they were enqueued */
static void polybuf_render_from_end(void)
{
	unsigned int i;

	for (i = __array_size(polybuf); i > pvr.polybuf_cnt_end; i--) {
		if (i > 1)
			poly_prefetch(&polybuf[i - 2]);

		if (polybuf[i - 1].flags & POLY_TA_DATA)
			ta_data_draw(&polybuf[i - 1]);
		else
			poly_draw_now(&polybuf[i - 1]);
		poly_discard(&polybuf[i - 1]);
	}

	pvr.polybuf_cnt_end = __array_size(polybuf);
	pvr.add_end = PT_BUF_CNT;
}

static void pt_buf_render(void)
{
	ta_data_copy(pt_buf, pvr.pt_cnt);

	/* The next poly can't reuse the last header */
	pvr.old_blending_is_none = false;
	pvr.pt_cnt = 0;
}

static inline struct vertex_coords
vertex_coords_cut(struct vertex_coords a, struct vertex_coords b,
		  unsigned int ucut)
{
	unsigned int factor = ((ucut - a.u) << 16) / (b.u - a.u);

	return (struct vertex_coords){
		.x = a.x + ((unsigned int)(b.x - a.x) * factor >> 16),
		.y = a.y + ((unsigned int)(b.y - a.y) * factor >> 16),
		.u = ucut,
		.v = a.v + ((unsigned int)(b.v - a.v) * factor >> 16),
	};
}

static inline uint32_t color_lerp(struct vertex_coords v1, struct vertex_coords v2,
				  unsigned int ucut, uint32_t c1, uint32_t c2)
{
	uint32_t maskRB = 0x00FF00FF; /* Mask for Red & Blue channels */
	uint32_t maskG = 0x0000FF00;  /* Mask for Green channel */
	unsigned int factor;
	uint32_t rb, g;

	if (unlikely(c1 != c2)) {
		factor = ((ucut - v1.u) << 8) / (v2.u - v1.u);

		/* Interpolate Red & Blue */
		rb = ((c2 & maskRB) - (c1 & maskRB)) * factor >> 8;

		/* Interpolate Green */
		g = ((c2 & maskG) - (c1 & maskG)) * factor >> 8;

		c1 += (rb & maskRB) | (g & maskG);
	}

	return c1;
}

static inline uint16_t poly_get_umin(const struct poly *poly)
{
	uint16_t umin = poly->coords[0].u;
	unsigned int i;

	for (i = 1; i < poly_get_vertex_count(poly); i++)
		if (poly->coords[i].u < umin)
			umin = poly->coords[i].u;

	return umin;
}

static inline uint16_t poly_get_umax(const struct poly *poly)
{
	uint16_t umax = poly->coords[0].u;
	unsigned int i;

	for (i = 1; i < poly_get_vertex_count(poly); i++)
		if (poly->coords[i].u > umax)
			umax = poly->coords[i].u;

	return umax;
}

__noinline
static void process_poly_multipage(struct poly *poly)
{
	unsigned int i, j, idx, nb, umin, ucut;
	struct poly poly2;
	bool single_left, left[3];

	if (poly->flags & POLY_4VERTEX) {
		/* 4-point multipage poly we need to scissor.
		 * To simplify things, cut it into two
		 * 3-point polys. */

		poly->flags &= ~POLY_4VERTEX;

		poly_copy(&poly2, poly);

		for (i = 1; i < 4; i++) {
			poly2.colors[i - 1] = poly2.colors[i];
			poly2.coords[i - 1] = poly2.coords[i];
		}

		process_poly(&poly2, true);
	}

	/* 3-point multipage poly */

	/* Get the U coordinate where to cut */
	umin = poly_get_umin(poly);
	ucut = __align_up(umin, 1 << (8 - poly->bpp));

	if (ucut == umin)
		ucut += 1 << (8 - poly->bpp);

	/* Count the number of vertices on the left side */
	for (i = 0, nb = 0; i < 3; i++) {
		left[i] = poly->coords[i].u < ucut;
		nb += left[i];
	}

	if (nb == 3) {
		/* False positive; all the points are in the same multipage. */
		return;
	}

	poly_copy(&poly2, poly);

	single_left = nb == 1;

	/* Get index of the vertex that's alone on its side */
	for (idx = 0; idx < 3 && (left[idx] ^ single_left); idx++);

	if (nb == 2) {
		/* 2 vertices on the left side, one on the right side */

		/* Update our poly from a triangle to a quad, where the vertices
		 * are the two points on the left, and the two intersection
		 * points. Then, create a second 3-point poly where the vertices
		 * are the point on the right, and the two intersection
		 * points. */
		for (i = 0, j = 0; i < 3; i++) {
			if (i == idx)
				continue;

			poly->colors[j] = poly2.colors[i];
			poly->coords[j++] = poly2.coords[i];

			poly2.colors[i] = color_lerp(poly2.coords[i],
						     poly2.coords[idx], ucut,
						     poly2.colors[i], poly2.colors[idx]);
			poly2.coords[i] = vertex_coords_cut(poly2.coords[i],
							    poly2.coords[idx],
							    ucut);

			poly->colors[j] = poly2.colors[i];
			poly->coords[j++] = poly2.coords[i];
		}

		poly->flags |= POLY_4VERTEX;
	} else {
		/* One vertex on the left side, two on the right side */

		/* Update our poly from a triangle to a quad, where the vertices
		 * are the two points on the left, and the two intersection
		 * points. Then, create a second 3-point poly where the vertices
		 * are the point on the right, and the two intersection
		 * points. */
		for (i = 0, j = 0; i < 3; i++) {
			if (i == idx)
				continue;

			poly2.colors[j] = color_lerp(poly->coords[idx],
						     poly->coords[i], ucut,
						     poly->colors[idx],
						     poly->colors[i]);
			poly2.coords[j++] = vertex_coords_cut(poly->coords[idx],
							      poly->coords[i],
							      ucut);
			poly2.colors[j] = poly->colors[i];
			poly2.coords[j++] = poly->coords[i];

			poly->colors[i] = poly2.colors[j - 2];
			poly->coords[i] = poly2.coords[j - 2];
		}

		poly2.flags |= POLY_4VERTEX;
	}

	/* Repeat the process on the right side */
	process_poly(&poly2, true);
}

static bool poly_should_clip(const struct poly *poly)
{
	unsigned int i;

	if (WITH_CLIPPING && pvr.clip_test) {
		if (poly->flags & POLY_NOCLIP)
			return false;

		for (i = 0; i < poly_get_vertex_count(poly); i++) {
			if (poly->coords[i].x < pvr.clip_x1
			    || poly->coords[i].x > pvr.clip_x2
			    || poly->coords[i].y < pvr.clip_y1
			    || poly->coords[i].y > pvr.clip_y2)
				return true;
		}
	}

	return false;
}

__pvr __attribute__((optimize(2)))
static void process_poly(struct poly *poly, bool scissor)
{
	struct texture_page *page;
	unsigned int i, offt;
	uint16_t umin, umax;
	uint8_t codebook;
	bool check_mask, set_mask, no_clip, opaque = true;
	pvr_list_t list;

	SNAPCNT(1, 1);
	/* A poly entirely inside the draw area needs no clipping (and no
	 * modifier volume: half the vertex bytes).  poly_should_clip() is false
	 * when the draw area matches the screen.  Tekken 3's draw area is
	 * y 20..468 on a 480-line screen, so testing only the area clipped
	 * every poly: 89% of vertices went out in the 64-byte format. */
	no_clip = !poly_should_clip(poly);
	if (WITH_CLIPPING && no_clip)
		poly->flags |= POLY_NOCLIP;

	if (!PVR_UNTEX_ONLY && (poly->flags & POLY_TEXTURED)) {
		if (scissor && unlikely(poly->bpp != TEXTURE_4BPP)) {
			umin = poly_get_umin(poly);
			umax = poly_get_umax(poly) - 1;

			/* If all our U values are above the page threshold, we
			 * can use the next page instead. */
			offt = umin >> (8 - poly->bpp);

			if (offt) {
				for (i = 0; i < poly_get_vertex_count(poly); i++)
					poly->coords[i].u -= offt << (8 - poly->bpp);

				poly->texpage_id = (poly->texpage_id + offt) % 32;
			}

			/* If the U values overlap a page boundary, cut our poly
			 * into smaller ones. */
			if (unlikely(offt != (umax >> (8 - poly->bpp))))
				process_poly_multipage(poly);

			for (i = 0; i < poly_get_vertex_count(poly); i++)
				poly->coords[i].u <<= poly->bpp;
		}

		page = poly_get_texture_page(poly);

		if (unlikely(poly->bpp == TEXTURE_16BPP)) {
			poly->tex = page->tex;
			opaque = false;
		} else {
			codebook = find_texture_codebook(page, poly->clut, &opaque);
			poly->voffset = get_voffset(poly->bpp, codebook);

			if (likely(poly->bpp == TEXTURE_4BPP))
				poly->tex = (pvr_ptr_t)&page->vq->codebook4[codebook];
			else
				poly->tex = (pvr_ptr_t)&page->vq->codebook8[codebook];
		}
	}

	if (!PVR_UNTEX_ONLY && likely(!(poly->flags & POLY_IGN_MASK))) {
		set_mask = pvr.set_mask;
		check_mask = pvr.check_mask;
	} else {
		/* No VRAM mask emulation in untextured-only mode: it costs
		 * four extra enqueue paths through this section. */
		set_mask = false;
		check_mask = false;
	}

	/* blending_mode is forced to NONE upstream, so the blended branch
	 * below is dead -- say so, or GCC still emits it. */
	if (PVR_UNTEX_ONLY || likely(poly->blending_mode == BLENDING_MODE_NONE)) {
		poly->zoffset = pvr.zoffset++;

		if (unlikely(check_mask)) {
			pvr.zoffset += 5;
			poly->flags |= POLY_CHECK_MASK;
			poly_enqueue(PVR_LIST_TR_POLY, poly);
		} else if (WITH_BILINEAR) {
			poly_enqueue(PVR_LIST_TR_POLY, poly);

			if (WITH_HYBRID_RENDERING && no_clip) {
				poly->zoffset = pvr.zoffset++;
				poly_enqueue(PVR_LIST_PT_POLY, poly);
			}
		} else {
			if (WITH_HYBRID_RENDERING && no_clip)
				list = opaque ? PVR_LIST_OP_POLY : PVR_LIST_PT_POLY;
			else
				list = PVR_LIST_TR_POLY;

			poly_enqueue(list, poly);
		}

		/* POLY_BRIGHT is only ever set off a texture's vertex colours,
		 * so in untextured-only mode it cannot be set. */
		if (!PVR_UNTEX_ONLY && unlikely(poly->flags & POLY_BRIGHT)) {
			/* Process a bright poly as a regular poly with additive
			 * blending */
			poly->flags &= ~POLY_BRIGHT;
			poly->blending_mode = BLENDING_MODE_ADD;
			poly->zoffset = pvr.zoffset++;
			poly_enqueue(PVR_LIST_TR_POLY, poly);
		}

		if (unlikely(set_mask)) {
			poly->blending_mode = BLENDING_MODE_NONE;
			poly->flags |= POLY_SET_MASK;
			poly->zoffset = pvr.zoffset++;
			poly_enqueue(PVR_LIST_TR_POLY, poly);
		}
	} else {
		/* For blended polys, incease the Z offset by 4, since we will
		 * render up to 4 polygons */
		poly->zoffset = pvr.zoffset;
		pvr.zoffset += 4;

		if (unlikely(check_mask))
			poly->flags |= POLY_CHECK_MASK;

		poly_enqueue(PVR_LIST_TR_POLY, poly);
		poly->flags &= ~POLY_CHECK_MASK;

		/* Mask poly */
		if (poly->flags & POLY_TEXTURED) {
			poly->blending_mode = BLENDING_MODE_NONE;
			poly->clut |= CLUT_IS_MASK;

			/* Process the mask poly as a regular one */
			process_poly(poly, false);
			return;
		}

		if (unlikely(set_mask)) {
			poly->flags |= POLY_SET_MASK;
			poly->zoffset = pvr.zoffset++;
			poly_enqueue(PVR_LIST_TR_POLY, poly);
		}
	}

	poly_discard(poly);
}

static void draw_line(int16_t x0, int16_t y0, uint32_t color0,
		      int16_t x1, int16_t y1, uint32_t color1,
		      enum blending_mode blending_mode)
{
	unsigned int up = y1 < y0;
	struct poly poly;

	/*   down:             up:
	 *
	 *   0  2                    3  5
	 *
	 *   1                          4
	 *             4       1
	 *
	 *          3  5       0  2
	 */

	poly_alloc_cache(&poly);

	poly = (struct poly){
		.blending_mode = blending_mode,
		.flags = POLY_4VERTEX,
		.colors = { color0, color0, color0, color1 },
		.coords = {
			[0] = { .x = x0, .y = y0 + up },
			[1] = { .x = x0, .y = y0 + !up },
			[2] = { .x = x0 + 1, .y = y0 + up },
			[3] = { .x = x1, .y = y1 + !up },
		},
	};

	process_poly(&poly, false);

	poly_alloc_cache(&poly);

	poly = (struct poly){
		.blending_mode = blending_mode,
		.flags = POLY_4VERTEX,
		.colors = { color0, color1, color1, color1 },
		.coords = {
			[0] = { .x = x0 + 1, .y = y0 + up },
			[1] = { .x = x1, .y = y1 + !up },
			[2] = { .x = x1 + 1, .y = y1 + up },
			[3] = { .x = x1 + 1, .y = y1 + !up },
		},
	};

	process_poly(&poly, false);
}

__noinline
static uint32_t get_line_length(const uint32_t *list, uint32_t *end, bool shaded)
{
	const uint32_t *pos = &list[3 + shaded];
	uint32_t len = 2;

	while (pos < end) {
		if ((*pos & 0xf000f000) == 0x50005000)
			break;

		pos += 1 + shaded;
		len++;
	}

	return len;
}

static uint32_t get_tex_vertex_color(uint32_t color)
{
	/* When rendering textured blended polys and rectangles, the brightest
	 * colors are 0x80; values above that are "brighter than bright",
	 * allowing the textures to be rendered up to twice as bright as how
	 * they are stored in memory.
	 *
	 * If each subpixel is below that threshold, we can simply double the
	 * vertex color values, which we are doing here. Otherwise, we have to
	 * handle the brighter pixel colors in the blending routine. */
	uint32_t mask = color & 0x808080;

	mask |= mask >> 1;
	mask |= mask >> 2;
	mask |= mask >> 4;

	return ((color & 0x7f7f7f) << 1)
		| (color & 0x010101)
		| mask;
}

static void clear_framebuffer(uint16_t x0, uint16_t y0,
			      uint16_t w0, uint16_t h0, uint16_t c)
{
	uint32_t *px32 = (uint32_t *)(gpu.vram + y0 * 1024 + x0);
	uint32_t color = c | ((uint32_t)c << 16);
	unsigned int i, j, k;

	for (i = 0; i < h0; i++) {
		for (j = 0; j < w0 / 16; j++) {
			dcache_alloc_line_with_value(px32++, color);

			for (k = 1; k < 8; k++)
				*px32++ = color;
		}

		px32 += 512 - w0 / 2;
	}
}

__noinline
static void cmd_clear_image(const union PacketBuffer *pbuffer)
{
	uint16_t x0, y0, w0, h0, color;
	int16_t x13, y01, x02, y23;
	uint32_t color32;
	struct poly poly;

	/* horizontal position / size work in 16-pixel blocks */
	x0 = pbuffer->U2[2] & 0x3f0;
	y0 = pbuffer->U2[3] & 0x1ff;
	w0 = ((pbuffer->U2[4] & 0x3f0) + 0xf) & ~0xf;
	h0 = pbuffer->U2[5] & 0x1ff;
	color = bgr24_to_bgr15(pbuffer->U4[0]);

	if (w0 + x0 > 1024)
		w0 = 1024 - x0;
	if (h0 + y0 > 512)
		h0 = 512 - y0;

	clear_framebuffer(x0, y0, w0, h0, color);

	pvr_update_caches(x0, y0, w0, h0, true);

	if (screen_bpp != 24 && overlap_draw_area(x0, y0, x0 + w0, y0 + h0)) {
		color32 = __builtin_bswap32(pbuffer->U4[0]) >> 8;

		x13 = max32(x0, pvr.start_x) - pvr.start_x;
		y01 = max32(y0, pvr.start_y) - pvr.start_y;
		x02 = min32(x0 + w0, pvr.start_x + gpu.screen.hres) - pvr.start_x;
		y23 = min32(y0 + h0, pvr.start_y + gpu.screen.vres) - pvr.start_y;

		poly_alloc_cache(&poly);

		poly = (struct poly){
			.blending_mode = BLENDING_MODE_NONE,
			.flags = POLY_IGN_MASK | POLY_4VERTEX | POLY_NOCLIP,
			.colors = { color32, color32, color32, color32 },
			.coords = {
				[0] = { .x = x02, .y = y01 },
				[1] = { .x = x13, .y = y01 },
				[2] = { .x = x02, .y = y23 },
				[3] = { .x = x13, .y = y23 },
			},
		};

		process_poly(&poly, false);
	}
}

static inline bool pvr_clip_test(void)
{
	return pvr.draw_x1 || pvr.draw_y1
		|| pvr.draw_x2 != gpu.screen.hres
		|| pvr.draw_y2 != gpu.screen.vres;
}

/* A polygon inside this window is inside the draw area, and can't be 1024 wide or
 * 512 high (the GPU drops those). A draw area without an edge gets one that is
 * well off the screen; what falls outside of the window is looked at in full. */
static void ft_quick_update_window(void)
{
	int x1 = pvr.clip_test ? pvr.clip_x1 : INT16_MIN;
	int x2 = pvr.clip_test ? pvr.clip_x2 : INT16_MAX;
	int y1 = pvr.clip_test ? pvr.clip_y1 : INT16_MIN;
	int y2 = pvr.clip_test ? pvr.clip_y2 : INT16_MAX;

	x1 = x1 < -200 ? -200 : x1;
	y1 = y1 < -16 ? -16 : y1;
	x2 = x2 > x1 + 1023 ? x1 + 1023 : x2;
	y2 = y2 > y1 + 511 ? y1 + 511 : y2;

	ft_quick.x0 = x1 - pvr.draw_offt_x;
	ft_quick.width = x2 - x1;
	ft_quick.y0 = y1 - pvr.draw_offt_y;
	ft_quick.height = y2 - y1;

	if (x2 < x1 || y2 < y1) {
		/* Nothing is inside */
		ft_quick.x0 = INT32_MAX / 2;
		ft_quick.width = 0;
	}
}

static uint16_t clip_hres, clip_vres;	/* the screen size clip_* was made for */

static void pvr_update_clip_test(void)
{
	clip_hres = gpu.screen.hres;
	clip_vres = gpu.screen.vres;
	pvr.clip_test = pvr_clip_test();
	pvr.clip_x1 = pvr.draw_x1 <= 0 ? INT16_MIN : pvr.draw_x1;
	pvr.clip_y1 = pvr.draw_y1 <= 0 ? INT16_MIN : pvr.draw_y1;
	pvr.clip_x2 = pvr.draw_x2 >= gpu.screen.hres ? INT16_MAX : pvr.draw_x2;
	pvr.clip_y2 = pvr.draw_y2 >= gpu.screen.vres ? INT16_MAX : pvr.draw_y2;
	ft_quick_update_window();
}

/* The game can change the screen size without setting the draw area again. */
static inline void pvr_check_screen_size(void)
{
	if (WITH_CLIPPING && unlikely(clip_hres != gpu.screen.hres
				      || clip_vres != gpu.screen.vres))
		pvr_update_clip_test();
}

/* A textured polygon's texture page, colour depth and blending mode stay set for the
 * rectangles, lines and untextured polygons after it, as if GP0 e1 had set them.
 * uv1: the packet word that holds them, or NULL. */
static inline const uint32_t *poly_page_word(const uint32_t *buf, uint32_t cmd)
{
	return &buf[4 + ((cmd >> 4) & 1)];
}

static void pvr_set_poly_page(const uint32_t *uv1)
{
	if (!uv1)
		return;

	pvr.gp1 = (pvr.gp1 & ~0x1ff) | ((*uv1 >> 16) & 0x1ff);
	pvr.settings.bpp = (enum texture_bpp)((pvr.gp1 >> 7) & 0x3);
	pvr.blending_mode = (enum blending_mode)((pvr.gp1 >> 5) & 0x3);
	pvr.page_x = pvr.gp1 & 0xf;
	pvr.page_y = pvr.gp1 >> 4;
}

/* FAST POLY PATH. The common polygon (opaque, no mask bits, fully inside the draw
 * area, untextured or 4bpp) goes straight from the GP0 packet to store-queue vertices:
 * no struct poly, no process_poly/poly_enqueue/poly_draw_now/draw_prim layers, the SQ
 * address kept in a register instead of pvr_dr_addr. It must send the TA exactly what
 * the general path sends (checked byte for byte in the SH4-timing lab). Anything else,
 * or any texture-page state that needs work first, returns false before touching any
 * state and the general path handles the packet. */
static inline uint64_t block_mask_fast(unsigned int umin, unsigned int umax,
				       unsigned int vmin, unsigned int vmax)
{
	/* get_block_mask() without the loops: columns of 64 u, rows of 16 v. */
	unsigned int lo, hi, horiz;
	uint64_t rows;

	if (umax <= (umin & ~63u) || vmax <= (vmin & ~15u))
		return 0;

	lo = umin >> 6;
	hi = (umax - 1) >> 6;
	horiz = ((2u << hi) - 1) & ~((1u << lo) - 1);

	lo = vmin >> 4;
	hi = (vmax - 1) >> 4;
	rows = (hi == 15 ? ~0ull : (1ull << (4 * (hi + 1))) - 1) & ~((1ull << (4 * lo)) - 1);

	return rows & (horiz * 0x1111111111111111ull);
}

static __attribute__((always_inline)) inline bool
fast_poly_t(const uint32_t *buf, const uint32_t cmd)
{
	/* Packet layout: vertex i's position word is at 1 + i * stride, its
	 * texcoord right after it, its colour right before it (multicolor) or
	 * at word 0. Two passes over the packet (bbox, then emit): no arrays,
	 * everything in registers. Every check that can refuse the polygon
	 * runs before the first state change, cheapest first. */
	const bool multicolor = cmd & 0x10, multiple = cmd & 0x08;
	const bool textured = cmd & 0x04, raw_tex = cmd & 0x01;
	const unsigned int nb = 3 + !!multiple;
	const unsigned int stride = 1 + !!textured + !!multicolor;
	const uint32_t *p;
	int x_min = INT16_MAX, x_max = INT16_MIN, y_min = INT16_MAX, y_max = INT16_MIN;
	unsigned int umin = 0xff, umax = 0, vmin = 0xff, vmax = 0, i;
	struct texture_page *page = NULL;
	pvr_ptr_t tex = NULL;
	uint16_t flags, voffset = 0, texpage = 0;
	uint32_t sq, c;
	bool bright = false;
	float z;

	if ((cmd & 0x02) | pvr.set_mask | pvr.check_mask | pvr.new_frame)
		return false;

	if (textured) {
		texpage = buf[1 + stride + 1] >> 16;
		if (((texpage >> 7) & 0x3) != TEXTURE_4BPP)
			return false;
		page = &pvr.textures4[texpage & 0x1f].base;
		if (unlikely(!page->tex))
			return false;
		if (!raw_tex) {
			/* bright: drawn now with the raw colours, plus a deferred
			 * additive pass in polybuf (what process_poly does) */
			for (i = 0; i < (multicolor ? nb : 1); i++) {
				c = buf[multicolor ? i * stride : 0];
				/* packet colour is BGR in bits 0..23: any byte > 0x80 */
				bright |= (c & 0xff) > 0x80 || (c & 0xff00) > 0x8000
					|| (c & 0xff0000) > 0x800000;
			}
			if (bright && (!WITH_HYBRID_RENDERING || WITH_BILINEAR
				       || unlikely(pvr.polybuf_cnt_start == pvr.polybuf_cnt_end)))
				return false;
		}
	}

	for (i = 0, p = buf + 1; i < nb; i++, p += stride) {
		int x = (int16_t)p[0], y = (int16_t)(p[0] >> 16);

		x_min = x < x_min ? x : x_min;
		x_max = x > x_max ? x : x_max;
		y_min = y < y_min ? y : y_min;
		y_max = y > y_max ? y : y_max;
		if (textured) {
			unsigned int u = (uint8_t)p[1], v = (uint8_t)(p[1] >> 8);

			umin = u < umin ? u : umin;
			umax = u > umax ? u : umax;
			vmin = v < vmin ? v : vmin;
			vmax = v > vmax ? v : vmax;
		}
	}

	if (x_max - x_min >= 1024 || y_max - y_min >= 512)
		return true;	/* too big: the general path drops it too */

	if (WITH_CLIPPING && pvr.clip_test) {
		/* x_to_xoffset() truncates to int16: monotonic unless it wraps */
		int x0 = x_min + pvr.draw_offt_x, x1 = x_max + pvr.draw_offt_x;
		int y0 = y_min + pvr.draw_offt_y, y1 = y_max + pvr.draw_offt_y;

		if (x0 < INT16_MIN || x1 > INT16_MAX || y0 < INT16_MIN || y1 > INT16_MAX
		    || x0 < pvr.clip_x1 || x1 > pvr.clip_x2
		    || y0 < pvr.clip_y1 || y1 > pvr.clip_y2)
			return false;
	}

	if (textured) {
		uint64_t bm, to_load;
		unsigned int codebook;
		bool opaque;

		bm = block_mask_fast(umin, umax, vmin, vmax);
		if (unlikely((page->inuse_mask | page->old_inuse_mask) & ~page->block_mask & bm))
			return false;	/* page must be discarded first */

		/* --- committed: state changes from here on --- */
		to_load = ~page->block_mask & bm;
		page->inuse_mask |= bm;
		if (unlikely(to_load))
			update_texture(page, texpage & 0x1f, to_load);

		codebook = find_texture_codebook(page, (buf[1 + 1] >> 16) & 0x7fff, &opaque);
		if (WITH_HYBRID_RENDERING && !opaque)
			return false;	/* PT list; nothing above is wrong to redo */
		voffset = get_voffset(TEXTURE_4BPP, codebook);
		tex = (pvr_ptr_t)&page->vq->codebook4[codebook];
	}

	SNAPCNT(14, 1);
	flags = (textured ? POLY_TEXTURED : 0) | (multiple ? POLY_4VERTEX : 0)
		| (WITH_CLIPPING ? POLY_NOCLIP : 0) | (bright ? POLY_BRIGHT : 0);
	z = get_zvalue(pvr.zoffset++);

	if (!(pvr.old_blending_is_none && pvr.old_flags == flags && tex == pvr.old_tex)) {
		pvr_poly_hdr_t *sq_hdr;

		if (WITH_CLIPPING && ((pvr.old_flags ^ flags) & POLY_NOCLIP))
			pvr_avoid_tile_clip_glitch();

		pvr.old_blending_is_none = true;
		pvr.old_flags = flags;
		pvr.old_tex = tex;

		sq_hdr = pvr_dr_target();
		copy32(sq_hdr, textured ? &poly_textured : &poly_nontextured);
		if (textured) {
			sq_hdr->m3 = (struct pvr_poly_hdr_mode3){
				.txr_base = to_pvr_txr_ptr(tex),
				.nontwiddled = true,
				.vq_en = true,
				.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
			};
		}
		pvr_dr_commit(sq_hdr);
	}

	/* Vertices: the SQ address lives in a register; both queues warmed once. */
	sq = pvr_dr_addr;
	for (i = 0; i < 2; i++) {
		pvr_vertex_t *w = (pvr_vertex_t *)(sq ^= 32);

		w->flags = PVR_CMD_VERTEX;
		w->z = z;
		w->oargb = 0;
		if (!textured)
			w->argb1 = 0;
	}

	c = 0xffffff;
	for (i = 0, p = buf + 1; i < nb; i++, p += stride) {
		register float fr0 asm("fr0") = (float)(int16_t)((int16_t)p[0] + pvr.draw_offt_x);
		register float fr1 asm("fr1") = (float)(int16_t)((int16_t)(p[0] >> 16) + pvr.draw_offt_y);
		register float fr2 asm("fr2") = 0.0f;
		register float fr3 asm("fr3") = 0.0f;
		pvr_vertex_t *vert;

		if (textured) {
			fr2 = (float)(uint8_t)p[1];
			fr3 = (float)((uint8_t)(p[1] >> 8) + voffset);
		}
		if (!(textured && raw_tex) && (i == 0 || multicolor)) {
			c = __builtin_bswap32(p[-1 - (multicolor ? 0 : i * stride)]) >> 8;
			if (textured && !bright)
				c = get_tex_vertex_color(c);
		}

		asm inline("ftrv xmtrx, fv0\n"
			   : "+f"(fr0), "+f"(fr1), "+f"(fr2), "+f"(fr3));

		vert = (pvr_vertex_t *)(sq ^= 32);
		if (i == nb - 1)
			vert->flags = PVR_CMD_VERTEX_EOL;
		vert->argb = c;
		vert->x = fr0;
		vert->y = fr1;
		if (textured) {
			vert->u = fr2 + COORDS_U_OFFSET;
			vert->v = fr3 + COORDS_V_OFFSET;
		} else {
			vert->argb0 = c;
		}
		__asm__ __volatile__("pref @%0"
				     : : "r"(vert), "m"(*(const char (*)[32])vert));
	}
	pvr_dr_addr = sq;

	if (textured && !raw_tex && unlikely(bright)) {
		/* the additive pass process_poly() queues for the TR list */
		struct poly *bp = &polybuf[--pvr.polybuf_cnt_end];
		uint32_t col = 0xffffff;

		poly_alloc_cache(bp);
		bp->texpage_id = texpage & 0x1f;
		bp->bpp = TEXTURE_4BPP;
		bp->blending_mode = BLENDING_MODE_ADD;
		bp->_pad = 0;
		bp->flags = flags & ~POLY_BRIGHT;
		bp->clut = (buf[1 + 1] >> 16) & 0x7fff;
		bp->zoffset = pvr.zoffset++;
		bp->voffset = voffset;
		bp->tex = tex;
		for (i = 0, p = buf + 1; i < 4; i++, p += stride) {
			if (i >= nb) {
				bp->colors[i] = 0;
				bp->coords[i] = (struct vertex_coords){ 0 };
				continue;
			}
			if (i == 0 || multicolor)
				col = __builtin_bswap32(p[-1 - (multicolor ? 0 : i * stride)]) >> 8;
			bp->colors[i] = col;
			bp->coords[i] = (struct vertex_coords){
				.x = x_to_xoffset((int16_t)p[0]),
				.y = y_to_yoffset((int16_t)(p[0] >> 16)),
				.u = (uint8_t)p[1],
				.v = (uint8_t)(p[1] >> 8),
			};
		}
	}

	return true;
}

/* Textured colour table: tex_col_lut[x] = get_tex_vertex_color() of one
 * channel (the function never carries between bytes), so a vertex colour is
 * three table loads instead of a byteswap and the doubling arithmetic. */
static uint8_t tex_col_lut[256] HOT_DATA(4);

/* Bright polys use their colours as they are */
static uint8_t bright_col_lut[256] HOT_DATA(4);

/* fast_tex_asm() found something missing that is quick to put right. Do that and
 * let it start over, rather than drawing the whole polygon in C. Nothing was
 * committed yet, and each of these removes its own cause. */
bool fast_tex_fix_cb(const uint32_t *buf, uint32_t cmd, struct texture_page *page,
		     uint32_t clut) __attribute__((used));
bool fast_tex_fix_clip(const uint32_t *buf, uint32_t cmd) __attribute__((used));

/* What fast_tex.S (fast_tex_asm) needs from this file. The assembly also uses
 * the pvr_renderer offsets asserted below and these bits of the word at 36:
 * new_frame 0, set_mask 2, check_mask 3, clip_test 4. */
struct ft_ctx {
	struct pvr_renderer *pvr;	/*   0 */
	void *old;			/*   4: &pvr.old_blending_is_none */
	struct cb_entry *cb_cache;	/*   8 */
	uint16_t *cb_epoch;		/*  12 */
	const uint8_t *lut;		/*  16 */
	const pvr_poly_hdr_t *tmpl;	/*  20 */
	uint16_t *inval;		/*  24 */
	const uint8_t *bright_lut;	/*  28: NULL if C must handle bright polys */
	unsigned int *bufs;		/*  32: &pvr.polybuf_cnt_start */
	struct pt_line *pt_buf;		/*  36 */
	const pvr_poly_hdr_t *pt_hdr;	/*  40 */
	struct texture_page *page4[32];	/*  44 */
	struct texture_page *page8[32];	/* 172 */
};
struct ft_ctx ft_ctx HOT_DATA(4) __attribute__((used, aligned(32)));
bool fast_tex_asm(const uint32_t *buf, uint32_t cmd);
bool fast_tex_c(const uint32_t *buf, const uint32_t cmd) __attribute__((used));

_Static_assert(offsetof(struct pvr_renderer, zoffset) == 8, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, clip_x1) == 12, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, clip_y1) == 14, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, clip_x2) == 16, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, clip_y2) == 18, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, draw_offt_x) == 24, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, draw_offt_y) == 26, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, inval_counter) == 38, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, old_flags)
	       == offsetof(struct pvr_renderer, old_blending_is_none) + 2, "fast_tex.S");
_Static_assert(offsetof(struct pvr_renderer, old_tex)
	       == offsetof(struct pvr_renderer, old_blending_is_none) + 4, "fast_tex.S");
_Static_assert(sizeof(struct ft_quick) == 32 && offsetof(struct ft_quick, key) == 16, "fast_tex.S");
_Static_assert(offsetof(struct texture_page, tex) == 8, "fast_tex.S");
_Static_assert(offsetof(struct texture_page, block_mask) == 12, "fast_tex.S");
_Static_assert(offsetof(struct texture_page, inuse_mask) == 20, "fast_tex.S");
_Static_assert(sizeof(struct cb_entry) == 12 && offsetof(struct cb_entry, clut) == 4
	       && offsetof(struct cb_entry, gen) == 6 && offsetof(struct cb_entry, epoch) == 8
	       && offsetof(struct cb_entry, codebook) == 10, "fast_tex.S");
_Static_assert(offsetof(struct ft_ctx, page4) == 44 && offsetof(struct ft_ctx, page8) == 172,
	       "fast_tex.S");
#define BUFS_OFFT(x) (offsetof(struct pvr_renderer, x) \
		      - offsetof(struct pvr_renderer, polybuf_cnt_start))
_Static_assert(BUFS_OFFT(polybuf_cnt_end) == 4 && BUFS_OFFT(pt_cnt) == 8
	       && BUFS_OFFT(add_end) == 12 && BUFS_OFFT(pt_old_tex) == 16,
	       "fast_tex.S");
_Static_assert(sizeof(struct pvr_vq_codebook_4bpp) == 256
	       && sizeof(struct pvr_vq_codebook_8bpp) == 2048
	       && NB_CODEBOOKS_4BPP == 249 && NB_CODEBOOKS_8BPP == 32, "fast_tex.S");
_Static_assert(WITH_CLIPPING, "fast_tex.S sets POLY_NOCLIP and tests the draw area");

static void tex_col_lut_init(void)
{
	unsigned int x;

	ft_ctx.pvr = &pvr;
	ft_ctx.old = &pvr.old_blending_is_none;
	ft_ctx.cb_cache = cb_cache;
	ft_ctx.cb_epoch = &cb_epoch;
	ft_ctx.lut = tex_col_lut;
	ft_ctx.tmpl = &poly_textured;
	ft_ctx.inval = &pvr.inval_counter;
	if (WITH_HYBRID_RENDERING && !WITH_BILINEAR)
		ft_ctx.bright_lut = bright_col_lut;
	ft_ctx.bufs = &pvr.polybuf_cnt_start;
	ft_ctx.pt_buf = pt_buf;
	ft_ctx.pt_hdr = poly_textured_pt;
	for (x = 0; x < 32; x++) {
		ft_ctx.page4[x] = &pvr.textures4[x].base;
		ft_ctx.page8[x] = &pvr.textures8[x].base;
	}

	for (x = 0; x < 256; x++)
		tex_col_lut[x] = (uint8_t)get_tex_vertex_color(x);
	for (x = 0; x < 256; x++)
		bright_col_lut[x] = x;

	poly_textured8 = poly_textured;
	poly_textured8.m2.u_size = PVR_UV_SIZE_512;

	poly_textured_pt[0] = poly_textured;
	poly_textured_pt[0].m0.list_type = PVR_LIST_PT_POLY;
	poly_textured_pt[0].m2.blend_src = PVR_BLEND_SRCALPHA;
	poly_textured_pt[0].m2.blend_dst = PVR_BLEND_INVSRCALPHA;
	poly_textured_pt[1] = poly_textured_pt[0];
	poly_textured_pt[1].m2.u_size = PVR_UV_SIZE_512;

	for (x = 0; x < 2; x++) {
		poly_textured_add[x] = poly_textured_pt[x];
		poly_textured_add[x].m0.list_type = PVR_LIST_TR_POLY;
		poly_textured_add[x].m2.blend_src = PVR_BLEND_ONE;
		poly_textured_add[x].m2.blend_dst = PVR_BLEND_ONE;
	}
}

/* One vertex into the store queue at sq: argb, v, u, (z kept), y, x written
 * backwards with pre-decrement stores, then the burst. */
static __attribute__((always_inline)) inline void
sq_vertex(uint32_t sq, uint32_t argb, float x, float y, float u, float v)
{
	uint32_t p = sq + 28;

	__asm__ __volatile__(
		"mov.l	%2,@-%0\n\t"
		"fmov.s	%3,@-%0\n\t"
		"fmov.s	%4,@-%0\n\t"
		"add	#-4,%0\n\t"
		"fmov.s	%5,@-%0\n\t"
		"fmov.s	%6,@-%0\n\t"
		"pref	@%0"
		: "+r"(p), "+m"(*(char (*)[32])sq)
		: "r"(argb), "f"(v), "f"(u), "f"(y), "f"(x));
}

__gpuhot __noinline
static void fast_tex_hdr(uint16_t flags, pvr_ptr_t tex, unsigned int bpp)
{
	pvr_poly_hdr_t *sq_hdr;

	if (WITH_CLIPPING && ((pvr.old_flags ^ flags) & POLY_NOCLIP))
		pvr_avoid_tile_clip_glitch();

	pvr.old_blending_is_none = true;
	pvr.old_flags = flags;
	pvr.old_tex = tex;

	/* the store queue is write-only: no bitfield stores into it */
	sq_hdr = pvr_dr_target();
	copy32(sq_hdr, bpp == TEXTURE_8BPP ? &poly_textured8 : &poly_textured);
	sq_hdr->m3 = (struct pvr_poly_hdr_mode3){
		.txr_base = to_pvr_txr_ptr(tex),
		.nontwiddled = true,
		.vq_en = true,
		.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
	};
	pvr_dr_commit(sq_hdr);
}

/* codebook cache miss; the texture blocks are loaded */
__gpuhot __noinline
bool fast_tex_fix_cb(const uint32_t *buf, uint32_t cmd, struct texture_page *page,
		     uint32_t clut)
{
	bool opaque;

	if (STUB_TEX)
		return fast_tex_c(buf, cmd);

	find_texture_codebook(page, clut, &opaque);

	return fast_tex_asm(buf, cmd);
}

/* the previous polygon was drawn with tile clipping */
__noinline
bool fast_tex_fix_clip(const uint32_t *buf, uint32_t cmd)
{
	pvr_avoid_tile_clip_glitch();
	pvr.old_flags |= POLY_NOCLIP;
	pvr.old_blending_is_none = false;	/* resend the header */

	return fast_tex_asm(buf, cmd);
}

/* A textured polygon for the PT list: same header and vertices as fast_tex_c()
 * writes to the TA, but stored in pt_buf. The caller checked there is room. */
__noinline
static void fast_tex_pt(const uint32_t *buf, uint32_t cmd, bool bright,
			unsigned int bpp, uint16_t voffset, pvr_ptr_t tex,
			unsigned int usub, unsigned int ushift, float z)
{
	const bool multicolor = cmd & 0x10, raw_tex = cmd & 0x01;
	const unsigned int nb = 3 + !!(cmd & 0x08);
	const unsigned int stride = 2 + multicolor;
	const int16_t ox = pvr.draw_offt_x, oy = pvr.draw_offt_y;
	struct pt_line *dst = &pt_buf[pvr.pt_cnt];
	const uint32_t *p;
	uint32_t c = 0xffffff;
	unsigned int i;

	if (!pvr.pt_cnt || tex != pvr.pt_old_tex) {
		pvr_poly_hdr_t *hdr = (pvr_poly_hdr_t *)dst++;

		dcache_alloc_line(hdr);
		copy32(hdr, &poly_textured_pt[bpp == TEXTURE_8BPP]);
		hdr->m3 = (struct pvr_poly_hdr_mode3){
			.txr_base = to_pvr_txr_ptr(tex),
			.nontwiddled = true,
			.vq_en = true,
			.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
		};
		pvr.pt_old_tex = tex;
	}

	for (i = 0, p = buf + 1; i < nb; i++, p += stride) {
		register float fr0 asm("fr0") = (float)(int16_t)((int16_t)p[0] + ox);
		register float fr1 asm("fr1") = (float)(int16_t)((int16_t)(p[0] >> 16) + oy);
		register float fr2 asm("fr2") = (float)(int)(((uint8_t)p[1] - usub) << ushift);
		register float fr3 asm("fr3") = (float)(int)((uint8_t)(p[1] >> 8) + voffset);
		pvr_vertex_t *vert = (pvr_vertex_t *)dst++;

		if (!raw_tex && (i == 0 || multicolor)) {
			uint32_t w = p[-1];

			if (bright)
				c = __builtin_bswap32(w) >> 8;
			else
				c = ((uint32_t)tex_col_lut[w & 0xff] << 16)
					| ((uint32_t)tex_col_lut[(w >> 8) & 0xff] << 8)
					| tex_col_lut[(w >> 16) & 0xff];
		}

		asm inline("ftrv xmtrx, fv0\n"
			   : "+f"(fr0), "+f"(fr1), "+f"(fr2), "+f"(fr3));

		dcache_alloc_line(vert);
		vert->flags = i == nb - 1 ? PVR_CMD_VERTEX_EOL : PVR_CMD_VERTEX;
		vert->x = fr0;
		vert->y = fr1;
		vert->z = z;
		vert->u = fr2 + COORDS_U_OFFSET;
		vert->v = fr3 + COORDS_V_OFFSET;
		vert->argb = c;
		vert->oargb = 0;
	}

	pvr.pt_cnt = dst - pt_buf;
}

/* the additive pass process_poly() queues for a bright polygon */
__noinline
static void fast_tex_bright(const uint32_t *buf, unsigned int nb, unsigned int stride,
			    bool multicolor, uint16_t flags, unsigned int page_id,
			    unsigned int bpp, uint16_t voffset, pvr_ptr_t tex,
			    unsigned int usub, unsigned int ushift)
{
	struct poly *bp = &polybuf[--pvr.polybuf_cnt_end];
	const uint32_t *p;
	uint32_t col = 0xffffff;
	unsigned int i;

	poly_alloc_cache(bp);
	bp->texpage_id = page_id;
	bp->bpp = bpp;
	bp->blending_mode = BLENDING_MODE_ADD;
	bp->_pad = 0;
	bp->flags = flags & ~POLY_BRIGHT;
	bp->clut = (buf[1 + 1] >> 16) & 0x7fff;
	bp->zoffset = pvr.zoffset++;
	bp->voffset = voffset;
	bp->tex = tex;
	for (i = 0, p = buf + 1; i < 4; i++, p += stride) {
		if (i >= nb) {
			bp->colors[i] = 0;
			bp->coords[i] = (struct vertex_coords){ 0 };
			continue;
		}
		if (i == 0 || multicolor)
			col = __builtin_bswap32(p[-1]) >> 8;
		bp->colors[i] = col;
		bp->coords[i] = (struct vertex_coords){
			.x = x_to_xoffset((int16_t)p[0]),
			.y = y_to_yoffset((int16_t)(p[0] >> 16)),
			.u = ((uint8_t)p[1] - usub) << ushift,
			.v = (uint8_t)(p[1] >> 8),
		};
	}
}

static inline void ta_vertex_copy(uint32_t *dst, const uint32_t *src, uint32_t z)
{
	dst[0] = src[0];
	dst[1] = src[1];
	dst[2] = src[2];
	dst[3] = z;
	dst[4] = src[4];
	dst[5] = src[5];
	dst[6] = src[6];
	dst[7] = src[7];
}

/* Second half of a bright polygon, called by fast_tex.S (which checked there is
 * room). A bright polygon is drawn twice with the same vertices: the base pass at
 * depth z, and an additive one just in front, in the TR list.
 * info: vertex count, 0x100 = 8bpp, 0x200 = the base pass is for the PT list.
 * If it is, vert is that finished pass in pt_buf. If not, vert is where the
 * additive pass goes, already complete, and the base pass is still to be sent. */
void fast_tex_bright_out(struct pt_line *vert, uint32_t info, pvr_ptr_t tex,
			 uint32_t z) __attribute__((used));
__gpuhot __noinline
void fast_tex_bright_out(struct pt_line *vert, uint32_t info, pvr_ptr_t tex,
			 uint32_t z)
{
	unsigned int i, nb = info & 0x7, bpp = (info >> 8) & 1;
	struct pt_line *rec;
	pvr_poly_hdr_t *hdr;
	struct poly *poly;
	uint16_t flags;
	uint32_t *sq;

	pvr.add_end -= nb + 1;
	rec = &pt_buf[pvr.add_end];
	hdr = (pvr_poly_hdr_t *)rec;

	dcache_alloc_line(hdr);
	copy32(hdr, &poly_textured_add[bpp]);
	hdr->m3 = (struct pvr_poly_hdr_mode3){
		.txr_base = to_pvr_txr_ptr(tex),
		.nontwiddled = true,
		.vq_en = true,
		.pixel_mode = PVR_PIXEL_MODE_ARGB1555,
	};

	if (info & 0x200) {
		for (i = 0; i < nb; i++) {
			dcache_alloc_line(&rec[i + 1]);
			ta_vertex_copy(rec[i + 1].w, vert[i].w, z + (1 << 8));
		}
	} else {
		flags = POLY_TEXTURED | POLY_NOCLIP | POLY_BRIGHT
			| (nb == 4 ? POLY_4VERTEX : 0);
		if (!(pvr.old_blending_is_none && pvr.old_flags == flags
		      && tex == pvr.old_tex))
			fast_tex_hdr(flags, tex, bpp);

		for (i = 0; i < nb; i++) {
			sq = (uint32_t *)pvr_dr_target();
			ta_vertex_copy(sq, vert[i].w, z);
			pvr_dr_commit(sq);
		}
	}

	poly = &polybuf[--pvr.polybuf_cnt_end];
	poly_alloc_cache(poly);
	poly->flags = POLY_TA_DATA;
	poly->colors[0] = pvr.add_end;
	poly->colors[1] = nb + 1;
}

/* FAST TEXTURED POLYGON (GP0 24-3f, not semi-transparent, 4bpp): one routine
 * for flat/gouraud/raw and 3/4 vertices so it stays in the I-cache. Same
 * checks, same state changes and the same TA bytes as fast_poly_t(). */
__noinline
bool fast_tex_c(const uint32_t *buf, const uint32_t cmd)
{
	const bool multicolor = cmd & 0x10, raw_tex = cmd & 0x01;
	const unsigned int nb = 3 + !!(cmd & 0x08);
	const unsigned int stride = 2 + multicolor;
	const uint32_t *p, *end = buf + 1 + nb * stride;
	int x_min, x_max, y_min, y_max;
	unsigned int umin, umax, vmin, vmax, i;
	struct texture_page *page;
	uint64_t bm, to_load;
	unsigned int codebook;
	pvr_ptr_t tex;
	uint16_t flags, voffset, texpage;
	uint32_t sq, c;
	unsigned int bpp, ushift = 0, usub = 0, page_id;
	bool bright = false, opaque;
	float z;

	if ((cmd & 0x02) | pvr.set_mask | pvr.check_mask | pvr.new_frame)
		return false;

	texpage = buf[1 + stride + 1] >> 16;
	bpp = (texpage >> 7) & 0x3;
	if (bpp > TEXTURE_8BPP)
		return false;
	page_id = texpage & 0x1f;

	if (!raw_tex) {
		for (i = 0; i < (multicolor ? nb : 1); i++) {
			c = buf[i * stride];
			bright |= (c & 0xff) > 0x80 || (c & 0xff00) > 0x8000
				|| (c & 0xff0000) > 0x800000;
		}
		if (bright && (!WITH_HYBRID_RENDERING || WITH_BILINEAR
			       || unlikely(pvr.polybuf_cnt_start == pvr.polybuf_cnt_end)))
			return false;
	}

	p = buf + 1;
	x_min = x_max = (int16_t)p[0];
	y_min = y_max = (int16_t)(p[0] >> 16);
	umin = umax = (uint8_t)p[1];
	vmin = vmax = (uint8_t)(p[1] >> 8);
	for (p += stride; p < end; p += stride) {
		int x = (int16_t)p[0], y = (int16_t)(p[0] >> 16);
		unsigned int u = (uint8_t)p[1], v = (uint8_t)(p[1] >> 8);

		x_min = x < x_min ? x : x_min;
		x_max = x > x_max ? x : x_max;
		y_min = y < y_min ? y : y_min;
		y_max = y > y_max ? y : y_max;
		umin = u < umin ? u : umin;
		umax = u > umax ? u : umax;
		vmin = v < vmin ? v : vmin;
		vmax = v > vmax ? v : vmax;
	}

	if (x_max - x_min >= 1024 || y_max - y_min >= 512)
		return true;	/* too big: the general path drops it too */

	if (bpp == TEXTURE_8BPP) {
		/* process_poly(): a page holds 128 8bpp texels across. Use
		 * the next page when every u is past it; a polygon across
		 * the boundary is cut by the general path. */
		unsigned int offt = umin >> 7;

		if (offt != ((uint16_t)(umax - 1) >> 7))
			return false;
		usub = offt << 7;
		page_id = (page_id + offt) % 32;
		ushift = 1;
		umin = (umin - usub) << 1;
		umax = (umax - usub) << 1;
		page = &pvr.textures8[page_id].base;
	} else {
		page = &pvr.textures4[page_id].base;
	}
	if (unlikely(!page->tex))
		return false;

	if (WITH_CLIPPING && pvr.clip_test) {
		int x0 = x_min + pvr.draw_offt_x, x1 = x_max + pvr.draw_offt_x;
		int y0 = y_min + pvr.draw_offt_y, y1 = y_max + pvr.draw_offt_y;

		if (x0 < INT16_MIN || x1 > INT16_MAX || y0 < INT16_MIN || y1 > INT16_MAX
		    || x0 < pvr.clip_x1 || x1 > pvr.clip_x2
		    || y0 < pvr.clip_y1 || y1 > pvr.clip_y2)
			return false;
	}

	/* umin..umax+1 / vmin..vmax+1 as fast_poly_t() passes them */
	bm = block_mask_fast(umin, umax, vmin, vmax);
	if (unlikely((page->inuse_mask | page->old_inuse_mask) & ~page->block_mask & bm))
		return false;	/* page must be discarded first */

	/* --- committed --- */
	to_load = ~page->block_mask & bm;
	page->inuse_mask |= bm;
	if (unlikely(to_load))
		update_texture(page, page_id, to_load);

	codebook = find_texture_codebook(page, (buf[1 + 1] >> 16) & 0x7fff, &opaque);
	if (WITH_HYBRID_RENDERING && !opaque && unlikely(pvr.pt_cnt + 5 > pvr.add_end))
		return false;	/* full: use polybuf. Nothing above is wrong to redo */
	if (bpp == TEXTURE_4BPP) {
		voffset = NB_CODEBOOKS_4BPP - 1 - codebook;
		tex = (pvr_ptr_t)&page->vq->codebook4[codebook];
	} else {
		voffset = (NB_CODEBOOKS_8BPP - 1 - codebook) * 16;
		tex = (pvr_ptr_t)&page->vq->codebook8[codebook];
	}

	SNAPCNT(14, 1);
	flags = POLY_TEXTURED | ((cmd & 0x08) ? POLY_4VERTEX : 0)
		| (WITH_CLIPPING ? POLY_NOCLIP : 0) | (bright ? POLY_BRIGHT : 0);
	z = get_zvalue(pvr.zoffset++);

	if (WITH_HYBRID_RENDERING && !opaque) {
		fast_tex_pt(buf, cmd, bright, bpp, voffset, tex, usub, ushift, z);
		goto out_bright;
	}

	if (!(pvr.old_blending_is_none && pvr.old_flags == flags && tex == pvr.old_tex)) {
		fast_tex_hdr(flags, tex, bpp);
	}

	sq = pvr_dr_addr;
	for (i = 0; i < 2; i++) {
		pvr_vertex_t *w = (pvr_vertex_t *)(sq ^= 32);

		w->flags = PVR_CMD_VERTEX;
		w->z = z;
		w->oargb = 0;
	}

	c = 0xffffff;
	const int16_t ox = pvr.draw_offt_x, oy = pvr.draw_offt_y;
	for (i = 0, p = buf + 1; i < nb; i++, p += stride) {
		register float fr0 asm("fr0") = (float)(int16_t)((int16_t)p[0] + ox);
		register float fr1 asm("fr1") = (float)(int16_t)((int16_t)(p[0] >> 16) + oy);
		register float fr2 asm("fr2") = (float)(int)(((uint8_t)p[1] - usub) << ushift);
		register float fr3 asm("fr3") = (float)(int)((uint8_t)(p[1] >> 8) + voffset);

		if (!raw_tex && (i == 0 || multicolor)) {
			uint32_t w = p[-1];

			if (bright)
				c = __builtin_bswap32(w) >> 8;
			else
				c = ((uint32_t)tex_col_lut[w & 0xff] << 16)
					| ((uint32_t)tex_col_lut[(w >> 8) & 0xff] << 8)
					| tex_col_lut[(w >> 16) & 0xff];
		}

		asm inline("ftrv xmtrx, fv0\n"
			   : "+f"(fr0), "+f"(fr1), "+f"(fr2), "+f"(fr3));

		sq ^= 32;
		if (i == nb - 1)
			((pvr_vertex_t *)sq)->flags = PVR_CMD_VERTEX_EOL;
		sq_vertex(sq, c, fr0, fr1, fr2 + COORDS_U_OFFSET, fr3 + COORDS_V_OFFSET);
	}
	pvr_dr_addr = sq;

out_bright:
	if (!raw_tex && unlikely(bright))
		fast_tex_bright(buf, nb, stride, multicolor, flags, page_id, bpp,
				voffset, tex, usub, ushift);

	return true;
}

/* One specialisation per flag combination (multicolor 0x10, 4 vertices 0x08,
 * textured 0x04, raw 0x01; semi-transparent 0x02 never takes the fast path):
 * with the flags constant GCC keeps the whole polygon in registers. */
#define FAST_POLY_V(f, ...) \
	__VA_ARGS__ __noinline static bool fast_poly_##f(const uint32_t *buf) \
	{ return fast_poly_t(buf, 0x20 | (f)); }
FAST_POLY_V(0x00) FAST_POLY_V(0x01, __gpuhot) FAST_POLY_V(0x04) FAST_POLY_V(0x05)
FAST_POLY_V(0x08) FAST_POLY_V(0x09, __gpuhot) FAST_POLY_V(0x0c) FAST_POLY_V(0x0d)
FAST_POLY_V(0x10) FAST_POLY_V(0x11) FAST_POLY_V(0x14) FAST_POLY_V(0x15)
FAST_POLY_V(0x18) FAST_POLY_V(0x19) FAST_POLY_V(0x1c) FAST_POLY_V(0x1d)

__gpuhot __noinline
static bool fast_poly_c(const uint32_t *buf, uint32_t cmd)
{
	switch (cmd & 0x1f) {
	case 0x00: return fast_poly_0x00(buf);
	case 0x01: return fast_poly_0x01(buf);
	case 0x04: return fast_poly_0x04(buf);
	case 0x05: return fast_poly_0x05(buf);
	case 0x08: return fast_poly_0x08(buf);
	case 0x09: return fast_poly_0x09(buf);
	case 0x0c: return fast_poly_0x0c(buf);
	case 0x0d: return fast_poly_0x0d(buf);
	case 0x10: return fast_poly_0x10(buf);
	case 0x11: return fast_poly_0x11(buf);
	case 0x14: return fast_poly_0x14(buf);
	case 0x15: return fast_poly_0x15(buf);
	case 0x18: return fast_poly_0x18(buf);
	case 0x19: return fast_poly_0x19(buf);
	case 0x1c: return fast_poly_0x1c(buf);
	case 0x1d: return fast_poly_0x1d(buf);
	default: return false;	/* semi-transparent */
	}
}

static inline bool fast_poly(const uint32_t *buf, uint32_t cmd)
{
	if (FAST_TEX && (cmd & 0x04))
		return fast_tex_asm(buf, cmd);

	return fast_poly_c(buf, cmd);
}

/* A textured, opaque rectangle is a quad with one colour: hand it to the fast path
 * as the GP0 2c/2d packet that draws the same thing. */
__gpuhot __noinline
static bool fast_sprite(const uint32_t *buf, uint32_t cmd)
{
	uint32_t q[9], uv, page;
	unsigned int w, h, x, y;

	switch ((cmd >> 3) & 0x3) {
	case 0:
		w = buf[3] & 0xffff;
		h = buf[3] >> 16;
		break;
	case 1:
		w = h = 1;
		break;
	case 2:
		w = h = 8;
		break;
	default:
		w = h = 16;
		break;
	}

	uv = buf[2] & 0xffff;
	if ((uv & 0xff) + w > 0xff || (uv >> 8) + h > 0xff)
		return false;	/* a packet's coordinates stop at 255 */

	page = pvr.page_y * 16 + pvr.page_x + ((uint32_t)pvr.settings.bpp << 7);
	x = buf[1] & 0xffff;
	y = buf[1] >> 16;

	cmd = 0x2c | (cmd & 0x01);
	q[0] = (buf[0] & 0xffffff) | (cmd << 24);
	q[1] = buf[1];
	q[2] = buf[2];
	q[3] = ((x + w) & 0xffff) | (y << 16);
	q[4] = (uv + w) | (page << 16);
	q[5] = x | ((y + h) << 16);
	q[6] = uv + (h << 8);
	q[7] = ((x + w) & 0xffff) | ((y + h) << 16);
	q[8] = uv + w + (h << 8);

	return fast_tex_asm(q, cmd);
}

/* One GP0 command, in list order. Called from process_gpu_commands() for
 * anything queued in cmdbuf, and straight from do_cmd_list() (DIRECT_GP0).
 * One copy: it is large, and the fast path keeps most polygons out of it. */
__pvr __noinline
static void
process_gpu_command(const union PacketBuffer *pbuffer, uint32_t cmd,
		    unsigned int len_polyline, bool fast_tried)
{
	bool multicolor = cmd & 0x10, multiple = cmd & 0x08;
	bool textured = cmd & 0x04, semi_trans = cmd & 0x02, raw_tex = cmd & 0x01;
	enum blending_mode blending_mode;
	struct poly poly;
	uint16_t draw_x, draw_y;
	bool draw_updated;

	(void)multiple;

	/* Everything opaque in untextured-only mode.  This is the one
	 * assignment keeping the whole blended branch of process_poly()
	 * and the four modes in poly_draw_now() reachable. */
	blending_mode = (semi_trans && !PVR_UNTEX_ONLY)
		? pvr.blending_mode : BLENDING_MODE_NONE;

	switch (cmd >> 5) {
	case 0x0:
		switch (cmd) {
		case 0x02:
			cmd_clear_image(pbuffer);
			break;

		default:
			/* VRAM access commands, or NOP */
			break;
		}
		break;

	case 0x7:
		switch (cmd) {
		case 0xe1:
			/* Set texture page */
			pvr.gp1 = (pvr.gp1 & ~0x7ff) | (pbuffer->U4[0] & 0x7ff);

			pvr.settings.bpp = (enum texture_bpp)((pvr.gp1 >> 7) & 0x3);
			pvr.blending_mode = (enum blending_mode)((pvr.gp1 >> 5) & 0x3);
			pvr.page_x = pvr.gp1 & 0xf;
			pvr.page_y = pvr.gp1 >> 4;
			break;

		case 0xe2:
			/* TODO: Set texture window */
			pvr.settings.mask_x = pbuffer->U4[0];
			pvr.settings.mask_y = pbuffer->U4[0] >> 5;
			pvr.settings.offt_x = pbuffer->U4[0] >> 10;
			pvr.settings.offt_y = pbuffer->U4[0] >> 15;
			break;

		case 0xe3:
			/* Set top-left corner of drawing area */
			draw_x = pbuffer->U4[0] & 0x3ff;
			draw_y = (pbuffer->U4[0] >> 10) & 0x1ff;
			draw_updated = draw_x - pvr.start_x != pvr.draw_x1
				|| draw_y - pvr.start_y != pvr.draw_y1;

			pvr.draw_x1 = draw_x - pvr.start_x;
			pvr.draw_y1 = draw_y - pvr.start_y;

			if (WITH_CLIPPING) {
				pvr_update_clip_test();

				if (!pvr.new_frame && draw_updated)
					pvr_add_clip(pvr.zoffset++);
			}
			break;

		case 0xe4:
			/* Set bottom-right corner of drawing area */
			draw_x = (pbuffer->U4[0] & 0x3ff) + 1;
			draw_y = ((pbuffer->U4[0] >> 10) & 0x1ff) + 1;
			draw_updated = draw_x - pvr.start_x != pvr.draw_x2
				|| draw_y - pvr.start_y != pvr.draw_y2;

			pvr.draw_x2 = draw_x - pvr.start_x;
			pvr.draw_y2 = draw_y - pvr.start_y;

			if (WITH_CLIPPING) {
				pvr_update_clip_test();

				if (!pvr.new_frame && draw_updated)
					pvr_add_clip(pvr.zoffset++);
			}
			break;

		case 0xe5:
			/* Set drawing offsets */
			pvr.draw_dx = ((int32_t)pbuffer->U4[0] << 21) >> 21;
			pvr.draw_dy = ((int32_t)pbuffer->U4[0] << 10) >> 21;
			pvr.draw_offt_x = pvr.draw_dx - pvr.start_x + gpu.screen.x;
			pvr.draw_offt_y = pvr.draw_dy - pvr.start_y + gpu.screen.y;
			ft_quick_update_window();
			if (0)
				pvr_printf("Set drawing offsets to %dx%d\n",
					   pvr.draw_dx, pvr.draw_dy);
			break;

		case 0xe6:
			/* VRAM mask settings */
			pvr.set_mask = !!(pbuffer->U4[0] & 0x1);
			pvr.check_mask = !!(pbuffer->U4[0] & 0x2);
			break;

		default:
			break;
		}
		break;

	case 4:
	case 5:
	case 6:
		/* VRAM access commands */
		break;

	case 0x1: {
		/* Monochrome/shaded non-textured polygon */
		if (FAST_POLY && !fast_tried && fast_poly(pbuffer->U4, cmd))
			break;
		int16_t x, x_min = INT16_MAX, x_max = INT16_MIN;
		int16_t y, y_min = INT16_MAX, y_max = INT16_MIN;
		unsigned int i, nb = 3 + !!multiple;
		const uint32_t *buf = pbuffer->U4;
		uint32_t texcoord[4];
		uint16_t texpage;
		bool bright = false;
		uint32_t val;

		poly_alloc_cache(&poly);

		poly = (struct poly){
			.colors = { 0xffffff },
		};

		if (textured && !PVR_UNTEX_ONLY)
			poly.flags |= POLY_TEXTURED;
		if (multiple)
			poly.flags |= POLY_4VERTEX;

		if (textured && raw_tex && !multicolor) {
			/* Skip color */
			buf++;
		}

		for (i = 0; i < nb; i++) {
			if (!(textured && raw_tex) && (i == 0 || multicolor)) {
				/* BGR->RGB swap */
				poly.colors[i] = __builtin_bswap32(*buf++) >> 8;

				if (textured && !PVR_UNTEX_ONLY) {
					bright |= (poly.colors[i] & 0xff) > 0x80
						|| (poly.colors[i] & 0xff00) > 0x8000
						|| (poly.colors[i] & 0xff0000) > 0x800000;
				}
			} else {
				if (textured && raw_tex && multicolor)
					buf++;

				poly.colors[i] = poly.colors[0];
			}

			val = *buf++;
			x = val;
			y = val >> 16;

			if (x < x_min)
				x_min = x;
			if (x > x_max)
				x_max = x;
			if (y < y_min)
				y_min = y;
			if (y > y_max)
				y_max = y;

			poly.coords[i].x = x_to_xoffset(x);
			poly.coords[i].y = y_to_yoffset(y);

			if (textured) {
				/* Consumed either way: the packet is
				 * this long regardless of whether we
				 * intend to texture with it. */
				texcoord[i] = *buf++;

				if (!PVR_UNTEX_ONLY) {
					poly.coords[i].u = (uint8_t)texcoord[i];
					poly.coords[i].v = (uint8_t)(texcoord[i] >> 8);
				}
			}
		}

		if (x_max - x_min >= 1024 || y_max - y_min >= 512) {
			/* Poly is too big */
			break;
		}

		if (textured && !raw_tex && !bright && !PVR_UNTEX_ONLY) {
			for (i = 0; i < nb; i++)
				poly.colors[i] = get_tex_vertex_color(poly.colors[i]);
		}

		if (textured && !PVR_UNTEX_ONLY) {
			texpage = texcoord[1] >> 16;

			poly.clut = (texcoord[0] >> 16) & 0x7fff;
			poly.bpp = (texpage >> 7) & 0x3;
			poly.texpage_id = texpage & 0x1f;

			if (semi_trans)
				blending_mode = (enum blending_mode)((texpage >> 5) & 0x3);
		}

		poly.blending_mode = blending_mode;

		if (bright)
			poly.flags |= POLY_BRIGHT;

		process_poly(&poly, textured && !PVR_UNTEX_ONLY);
		break;
	}

	case 0x2: {
		/* Monochrome/shaded line */
		const uint32_t *buf = pbuffer->U4;

		if (PVR_UNTEX_ONLY)
			break;
		uint32_t oldcolor, color, val;
		int16_t x, y, oldx, oldy;
		unsigned int i;

		/* BGR->RGB swap */
		color = __builtin_bswap32(*buf++) >> 8;
		oldcolor = color;

		val = *buf++;
		oldx = x_to_xoffset((int16_t)val);
		oldy = y_to_yoffset((int16_t)(val >> 16));

		for (i = 0; i < len_polyline - 1; i++) {
			if (multicolor)
				color = __builtin_bswap32(*buf++) >> 8;

			val = *buf++;
			x = x_to_xoffset((int16_t)val);
			y = y_to_yoffset((int16_t)(val >> 16));

			if (oldx > x)
				draw_line(x, y, color, oldx, oldy, oldcolor, blending_mode);
			else
				draw_line(oldx, oldy, oldcolor, x, y, color, blending_mode);

			oldx = x;
			oldy = y;
			oldcolor = color;
		}
		break;
	}

	case 0x3: {
		/* Monochrome rectangle */
		uint16_t w, h, x0, y0, x1, y1;

		/* Sprites are overwhelmingly textured; in untextured
		 * mode they would all be flat quads and they are not
		 * what this measures. */
		if (PVR_UNTEX_ONLY)
			break;

		if (FAST_POLY && FAST_TEX && textured && !semi_trans
		    && fast_sprite(pbuffer->U4, cmd))
			break;

		bool bright = false;
		uint32_t color;
		uint16_t flags = POLY_4VERTEX;

		if (!textured || !raw_tex) {
			/* BGR->RGB swap */
			color = __builtin_bswap32(pbuffer->U4[0]) >> 8;
		} else {
			color = 0xffffff;
		}

		if (textured && !raw_tex) {
			bright = (color & 0xff) > 0x80
				|| (color & 0xff00) > 0x8000
				|| (color & 0xff0000) > 0x800000;

			if (!bright)
				color = get_tex_vertex_color(color);
		}

		x0 = (int16_t)pbuffer->U4[1];
		y0 = (int16_t)(pbuffer->U4[1] >> 16);

		if ((cmd & 0x18) == 0x18) {
			w = 16;
			h = 16;
		} else if (cmd & 0x10) {
			w = 8;
			h = 8;
		} else if (cmd & 0x08) {
			w = 1;
			h = 1;
		} else {
			w = pbuffer->U2[4 + 2 * !!textured];
			h = pbuffer->U2[5 + 2 * !!textured];
		}

		x1 = x_to_xoffset(x0 + w);
		x0 = x_to_xoffset(x0);
		y1 = y_to_yoffset(y0 + h);
		y0 = y_to_yoffset(y0);

		poly_alloc_cache(&poly);

		if (bright)
			flags |= POLY_BRIGHT;
		if (textured)
			flags |= POLY_TEXTURED;

		poly = (struct poly){
			.blending_mode = blending_mode,
			.colors = { color, color, color, color },
			.coords = {
				[0] = { .x = x1, .y = y0 },
				[1] = { .x = x0, .y = y0 },
				[2] = { .x = x1, .y = y1 },
				[3] = { .x = x0, .y = y1 },
			},
			.flags = flags,
		};

		if (textured) {
			poly.bpp = pvr.settings.bpp;
			poly.texpage_id = pvr.page_y * 16 + pvr.page_x;
			poly.clut = pbuffer->U2[5] & 0x7fff;

			poly.coords[1].u = poly.coords[3].u = pbuffer->U1[8];
			poly.coords[0].u = poly.coords[2].u = pbuffer->U1[8] + w;

			poly.coords[0].v = poly.coords[1].v = pbuffer->U1[9];
			poly.coords[2].v = poly.coords[3].v = pbuffer->U1[9] + h;
		}

		process_poly(&poly, textured);
		break;
	}

	default:
		pvr_printf("Unhandled GPU CMD: 0x%lx\n", cmd);
		break;
	}
}

/* FLOOR_TEST polygon: packet words to store-queue vertices and nothing else. */
static __attribute__((always_inline)) inline void
floor_poly_t(const uint32_t *buf, const uint32_t cmd)
{
	const bool multicolor = cmd & 0x10, textured = cmd & 0x04, raw_tex = cmd & 0x01;
	const unsigned int nb = 3 + !!(cmd & 0x08);
	const unsigned int stride = 1 + !!textured + !!multicolor;
	const uint16_t flags = 0x4000 | (textured ? POLY_TEXTURED : 0);
	const uint32_t *p;
	uint32_t sq, c;
	unsigned int i;
	float z;

	if (unlikely(pvr.new_frame))
		pvr_start_scene(WITH_HYBRID_RENDERING ? PVR_LIST_OP_POLY : PVR_LIST_PT_POLY);

	SNAPCNT(14, 1);
	z = get_zvalue(pvr.zoffset++);

	if (unlikely(!pvr.old_blending_is_none || pvr.old_flags != flags)) {
		pvr_poly_hdr_t *sq_hdr;

		pvr.old_blending_is_none = true;
		pvr.old_flags = flags;
		pvr.old_tex = NULL;

		sq_hdr = pvr_dr_target();
		copy32(sq_hdr, textured ? &poly_textured : &poly_nontextured);
		pvr_dr_commit(sq_hdr);
	}

	sq = pvr_dr_addr;
	for (i = 0; i < 2; i++) {
		pvr_vertex_t *w = (pvr_vertex_t *)(sq ^= 32);

		w->flags = PVR_CMD_VERTEX;
		w->z = z;
		w->oargb = 0;
		if (!textured)
			w->argb1 = 0;
	}

	c = 0xffffff;
	for (i = 0, p = buf + 1; i < nb; i++, p += stride) {
		register float fr0 asm("fr0") = (float)(int16_t)((int16_t)p[0] + pvr.draw_offt_x);
		register float fr1 asm("fr1") = (float)(int16_t)((int16_t)(p[0] >> 16) + pvr.draw_offt_y);
		register float fr2 asm("fr2") = 0.0f;
		register float fr3 asm("fr3") = 0.0f;
		pvr_vertex_t *vert;

		if (textured) {
			fr2 = (float)(uint8_t)p[1];
			fr3 = (float)(uint8_t)(p[1] >> 8);
		}
		if (!(textured && raw_tex) && (i == 0 || multicolor)) {
			c = __builtin_bswap32(p[-1 - (multicolor ? 0 : i * stride)]) >> 8;
			if (textured)
				c = get_tex_vertex_color(c);
		}

		asm inline("ftrv xmtrx, fv0\n"
			   : "+f"(fr0), "+f"(fr1), "+f"(fr2), "+f"(fr3));

		vert = (pvr_vertex_t *)(sq ^= 32);
		if (i == nb - 1)
			vert->flags = PVR_CMD_VERTEX_EOL;
		vert->argb = c;
		vert->x = fr0;
		vert->y = fr1;
		if (textured) {
			vert->u = fr2 + COORDS_U_OFFSET;
			vert->v = fr3 + COORDS_V_OFFSET;
		} else {
			vert->argb0 = c;
		}
		__asm__ __volatile__("pref @%0"
				     : : "r"(vert), "m"(*(const char (*)[32])vert));
	}
	pvr_dr_addr = sq;
}

#define FLOOR_POLY_V(f) \
	__noinline static void floor_poly_##f(const uint32_t *buf) \
	{ floor_poly_t(buf, 0x20 | (f)); }
FLOOR_POLY_V(0x00) FLOOR_POLY_V(0x01) FLOOR_POLY_V(0x04) FLOOR_POLY_V(0x05)
FLOOR_POLY_V(0x08) FLOOR_POLY_V(0x09) FLOOR_POLY_V(0x0c) FLOOR_POLY_V(0x0d)
FLOOR_POLY_V(0x10) FLOOR_POLY_V(0x11) FLOOR_POLY_V(0x14) FLOOR_POLY_V(0x15)
FLOOR_POLY_V(0x18) FLOOR_POLY_V(0x19) FLOOR_POLY_V(0x1c) FLOOR_POLY_V(0x1d)

static inline void floor_poly(const uint32_t *buf, uint32_t cmd)
{
	switch (cmd & 0x1d) {
	case 0x00: floor_poly_0x00(buf); break;
	case 0x01: floor_poly_0x01(buf); break;
	case 0x04: floor_poly_0x04(buf); break;
	case 0x05: floor_poly_0x05(buf); break;
	case 0x08: floor_poly_0x08(buf); break;
	case 0x09: floor_poly_0x09(buf); break;
	case 0x0c: floor_poly_0x0c(buf); break;
	case 0x0d: floor_poly_0x0d(buf); break;
	case 0x10: floor_poly_0x10(buf); break;
	case 0x11: floor_poly_0x11(buf); break;
	case 0x14: floor_poly_0x14(buf); break;
	case 0x15: floor_poly_0x15(buf); break;
	case 0x18: floor_poly_0x18(buf); break;
	case 0x19: floor_poly_0x19(buf); break;
	case 0x1c: floor_poly_0x1c(buf); break;
	default:   floor_poly_0x1d(buf); break;
	}
}

__pvr
static void process_gpu_commands(void)
{
	unsigned int cmd_offt, len_polyline = 0;
	const union PacketBuffer *pbuffer;
	uint32_t cmd, len;
	const uint32_t *page_word = NULL;
	bool fast;

#if WITH_SH4_SNAPSHOT
	if (sh4snap_no_pvr) {
		/* SH4-timing snapshot run: no PowerVR work */
		pvr.cmdbuf_offt = 0;
		return;
	}
#endif

	SNAPCNT(10, 1);
	pvr_check_screen_size();
	for (cmd_offt = 0; cmd_offt < pvr.cmdbuf_offt; cmd_offt += 1 + len) {
		pbuffer = (const union PacketBuffer *)&cmdbuf[cmd_offt];
		SNAPCNT(0, 1);

		cmd = pbuffer->U4[0] >> 24;
		len = cmd_lengths[cmd];

		if (unlikely((cmd >> 5) == 0x2)) {
			if (unlikely(cmd & 0x08)) {
				len_polyline = get_line_length((uint32_t *)pbuffer,
							       (uint32_t *)0xffffffff,
							       cmd & 0x10);
				len += (len_polyline - 2) << !!(cmd & 0x10);
			} else {
				len_polyline = 2;
			}
		}

		dcache_pref_line(&cmdbuf[cmd_offt + 1 + len]);

		fast = FAST_POLY && (cmd & 0xe2) == 0x20;
		if (!fast || !fast_poly(pbuffer->U4, cmd)) {
			if (!fast) {
				pvr_set_poly_page(page_word);
				page_word = NULL;
			}
			process_gpu_command(pbuffer, cmd, len_polyline, fast);
		}

		if ((cmd & 0xe4) == 0x24)
			page_word = poly_page_word(pbuffer->U4, cmd);
	}

	pvr_set_poly_page(page_word);
	pvr.cmdbuf_offt = 0;
}

/* DIRECT_GP0: draw commands as they are read, for the current list. */
static bool draw_direct;
static bool in_batch;	/* renderer_batch_begin() already decided */
static unsigned int matrix_depth;	/* see matrix_save() */

/* Called with the renderer matrix loaded, at the start of a list. Starting a scene
 * waits until the PVR took the previous one, which can be as late as the next vblank;
 * don't make the emulated CPU wait for that, queue the commands as before. */
static void draw_direct_update(void)
{
	draw_direct = !SNAP_NO_PVR
		&& (!pvr.new_frame || pvr_check_ready() == 0);

	/* Anything queued by an earlier list comes first */
	if (draw_direct && pvr.cmdbuf_offt)
		process_gpu_commands();

	pvr_check_screen_size();
}

/* Append n words to cmdbuf. cmdbuf is only ever filled forward, so a word that starts a
 * cache line starts a line with no data yet: movca.l allocates it without reading it from RAM
 * (memcpy's store would miss and fetch the line first). Inline: most commands are 4-13 words. */
static inline void cmdbuf_append(uint32_t *dst, const uint32_t *src, unsigned int n)
{
	do {
		uint32_t v = *src++;

		if (!((uintptr_t)dst & 31))
			/* The whole line is an output: its old contents are lost */
			__asm__("movca.l %2,@%1" : "=m"(*(char (*)[32])dst)
				: "r"(dst), "z"(v));
		else
			*dst = v;
		dst++;
	} while (--n);
}

/* gput_poly_base*() by (cmd >> 2) & 5: bit 0 textured, bit 2 multicolor */
static const uint16_t poly_gput[8] = {
	[0] = gput_poly_base(),   [1] = gput_poly_base_t(),
	[4] = gput_poly_base_g(), [5] = gput_poly_base_gt(),
};

__attribute__((section(".text.gpucold")))
int do_cmd_list(uint32_t *list, int list_len,
		int *cycles_sum_out, int *cycles_last, int *last_cmd)
{
	bool multicolor, multiple, textured;
	int cpu_cycles_sum = 0, cpu_cycles = *cycles_last;
	uint32_t cmd = 0, len;
	uint32_t *list_start = list;
	uint32_t *list_end = list + list_len;
	const union PacketBuffer *pbuffer;
	unsigned int i, len_polyline = 2;

	if (DRAW_IN_LIST) {
		matrix_save();
		if (DIRECT_GP0 && !in_batch)
			draw_direct_update();
	}
	const bool direct = DIRECT_GP0 && draw_direct;

	for (; list < list_end; list += 1 + len)
	{
		cmd = *list >> 24;

		if (FLOOR_TEST && likely((cmd & 0xe0) == 0x20)) {
			len = cmd_lengths[cmd];
			if (unlikely(list + 1 + len > list_end)) {
				cmd = -1;
				break;
			}
			if (!SNAP_NO_PVR) {
				if (unlikely(pvr.cmdbuf_offt))
					process_gpu_commands();
				floor_poly(list, cmd);
			}
			gput_sum(cpu_cycles_sum, cpu_cycles, poly_gput[(cmd >> 2) & 5]);
			continue;
		}

		if (likely((cmd & 0xe0) == 0x20)) {
			/* Polygon: draw or copy it and charge its GPU time;
			 * nothing else in the loop below applies to GP0 20-3f. */
			len = cmd_lengths[cmd];
			if (unlikely(list + 1 + len > list_end)) {
				cmd = -1;
				break;
			}
			if (likely(direct)) {
				const bool fast = FAST_POLY && !(cmd & 0x02);

				if (!fast || !fast_poly(list, cmd))
					process_gpu_command((const union PacketBuffer *)list,
							    cmd, 0, fast);
				if (cmd & 0x04)
					pvr_set_poly_page(poly_page_word(list, cmd));
			} else {
				if (unlikely(pvr.cmdbuf_offt + len >= __array_size(cmdbuf)))
					renderer_flush_queues();
				cmdbuf_append(&cmdbuf[pvr.cmdbuf_offt], list, len + 1);
				pvr.cmdbuf_offt += len + 1;
			}
			if (cmd & 0x04)
				pvr.new_gp1 = (pvr.new_gp1 & ~0x1ff)
					| ((*poly_page_word(list, cmd) >> 16) & 0x1ff);
			gput_sum(cpu_cycles_sum, cpu_cycles, poly_gput[(cmd >> 2) & 5]);
			continue;
		}

		multicolor = cmd & 0x10;
		multiple = cmd & 0x08;
		textured = cmd & 0x04;

		len = cmd_lengths[cmd];

		if (unlikely((cmd >> 5) == 0x2)) {
			if (unlikely(multiple)) {
				/* Handle polylines */
				len_polyline = get_line_length(list, list_end,
							       multicolor);
				len += (len_polyline - 2) << !!multicolor;
			} else {
				len_polyline = 2;
			}
		}

		if (unlikely(list + 1 + len > list_end)) {
			cmd = -1;
			break;
		}

		pbuffer = (const union PacketBuffer *)list;

		if (direct) {
			process_gpu_command(pbuffer, cmd, len_polyline, false);
		} else {
			if (unlikely(pvr.cmdbuf_offt + len >= __array_size(cmdbuf))) {
				/* No more space in command buffer?
				 * Flush what we queued so far. */
				renderer_flush_queues();
			}

			cmdbuf_append(&cmdbuf[pvr.cmdbuf_offt], list, len + 1);
			pvr.cmdbuf_offt += len + 1;
		}

		switch (cmd >> 5) {
		case 0x0:
			switch (cmd) {
			case 0x02:
				gput_sum(cpu_cycles_sum, cpu_cycles,
					 gput_fill(pbuffer->U2[4] & 0x3ff,
						   pbuffer->U2[5] & 0x1ff));
				break;

			case 0x00:
				/* NOP */
				break;

			default:
				/* VRAM access commands.
				 * These might update PSX textures or palettes
				 * that were already used for the current frame;
				 * so we need to render everything we queued
				 * until now. */
				renderer_flush_queues();
				break;
			}
			break;

		case 0x7:
			if (cmd == 0xe1)
				pvr.new_gp1 = (pvr.new_gp1 & ~0x7ff) | (pbuffer->U4[0] & 0x7ff);
			gpu.ex_regs[cmd & 0x7] = *(unsigned int *)pbuffer;
			break;

		case 4:
		case 5:
		case 6:
			/* VRAM access commands */
			goto out;

		case 0x1: {
			if (multicolor && textured)
				gput_sum(cpu_cycles_sum, cpu_cycles, gput_poly_base_gt());
			else if (textured)
				gput_sum(cpu_cycles_sum, cpu_cycles, gput_poly_base_t());
			else if (multicolor)
				gput_sum(cpu_cycles_sum, cpu_cycles, gput_poly_base_g());
			else
				gput_sum(cpu_cycles_sum, cpu_cycles, gput_poly_base());

			break;
		}

		case 0x2: {
			/* Monochrome/shaded line */
			for (i = 0; i < len_polyline - 1; i++)
				gput_sum(cpu_cycles_sum, cpu_cycles, gput_line(0));
			break;
		}

		case 0x3: {
			uint16_t w, h;

			if ((cmd & 0x18) == 0x18) {
				w = 16;
				h = 16;
			} else if (cmd & 0x10) {
				w = 8;
				h = 8;
			} else if (cmd & 0x08) {
				w = 1;
				h = 1;
			} else {
				w = pbuffer->U2[4 + 2 * !!textured];
				h = pbuffer->U2[5 + 2 * !!textured];
			}

			gput_sum(cpu_cycles_sum, cpu_cycles, gput_sprite(w, h));
			break;
		}

		default:
			break;
		}
	}

out:
	if (DRAW_IN_LIST)
		matrix_restore();

	gpu.ex_regs[1] &= ~0x1ff;
	gpu.ex_regs[1] |= pvr.new_gp1 & 0x1ff;

	*cycles_sum_out += cpu_cycles_sum;
	*cycles_last = cpu_cycles;
	*last_cmd = cmd;
	return list - list_start;
}

static void reset_texture_page(struct texture_page *page)
{
	if (page->tex) {
		page->old_inuse_mask = page->inuse_mask;
		page->inuse_mask = 0;
	}
}

static void reset_texture_pages(void)
{
	unsigned int i;

	for (i = 0; i < 32; i++) {
		reset_texture_page(&pvr.textures16_mask[i].base);
		reset_texture_page(&pvr.textures16[i].base);
		reset_texture_page(&pvr.textures8[i].base);
		reset_texture_page(&pvr.textures4[i].base);
	}
}

void hw_render_start(void)
{
	pvr.new_frame = 1;
	pvr.has_bg = 0;
	pvr.zoffset = 3;
	pvr.inval_counter_at_start = pvr.inval_counter;
	pvr.cmdbuf_offt = 0;
	pvr.old_blending_is_none = false;
	pvr.polybuf_cnt_start = 0;
	pvr.polybuf_cnt_end = __array_size(polybuf);
	pvr.pt_cnt = 0;
	pvr.add_end = PT_BUF_CNT;
	pvr.nb_clips = 0;

	reset_texture_pages();
}

static void pvr_render_black_square(uint16_t x0, uint16_t x1,
				    uint16_t y0, uint16_t y1,
				    float z)
{
	struct vertex_coords coords[4] = {
		{ x0, y0 }, { x1, y0 }, { x0, y1 }, { x1, y1 },
	};
	static const uint32_t colors[4] = { 0 };

	draw_prim(NULL, coords, 0.0f, colors, 4, z, 0, POLY_NOCLIP);
}

static void pvr_render_outlines(void)
{
	/* In front of everything, including what pvr_render_fb() adds later */
	float z = get_zvalue(pvr.zoffset + 256);
	pvr_poly_hdr_t *sq_hdr;

	sq_hdr = pvr_dr_target();
	copy32(sq_hdr, &op_black_header);
	pvr_dr_commit(sq_hdr);

	if (gpu.screen.x)
		pvr_render_black_square(0, gpu.screen.x, 0, gpu.screen.vres, z);
	if (gpu.screen.x + gpu.screen.w < gpu.screen.hres)
		pvr_render_black_square(gpu.screen.x + gpu.screen.w, gpu.screen.hres,
					0, gpu.screen.vres, z);
	if (gpu.screen.y)
		pvr_render_black_square(0, gpu.screen.hres, 0, gpu.screen.y, z);
	if (gpu.screen.y + gpu.screen.h < gpu.screen.vres)
		pvr_render_black_square(0, gpu.screen.hres,
					gpu.screen.y + gpu.screen.h,
					gpu.screen.vres, z);
}

static void render_mod_strip(const struct cube_vertex *vertices,
			     size_t count, uint32_t mode)
{
	unsigned int i, curr_mode = PVR_MODIFIER_OTHER_POLY;
	pvr_poly_hdr_t *sq_hdr;
	float *mod;

	for (i = 0; i < count - 2; i++) {
		if (i == count - 3)
			curr_mode = mode;

		sq_hdr = pvr_dr_target();
		pvr_mod_compile(sq_hdr, PVR_LIST_TR_MOD, curr_mode, PVR_CULLING_NONE);
		pvr_dr_commit(sq_hdr);

		mod = pvr_dr_target();
		*(uint32_t *)mod = PVR_CMD_VERTEX_EOL;
		mod[1] = vertices[i + 0].x;
		mod[2] = vertices[i + 0].y;
		mod[3] = vertices[i + 0].z;
		mod[4] = vertices[i + 1].x;
		mod[5] = vertices[i + 1].y;
		mod[6] = vertices[i + 1].z;
		mod[7] = vertices[i + 2].x;

		pvr_dr_commit(mod);
		mod = pvr_dr_target();

		mod[0] = vertices[i + 2].y;
		mod[1] = vertices[i + 2].z;
		pvr_dr_commit(mod);
	}
}

static void render_mod_cube(float x1, float y1, float z1,
			    float x2, float y2, float z2)
{
	const struct cube_vertex cube_vertices_part1[] = {
		{ x1, y1, z2 },
		{ x1, y2, z2 },
		{ x2, y1, z2 },
		{ x2, y2, z2 },
		{ x2, y1, z1 },
		{ x2, y2, z1 },
		{ x1, y1, z1 },
		{ x1, y2, z1 },
	};
	const struct cube_vertex cube_vertices_part2[] = {
		{ x2, y2, z2 },
		{ x2, y2, z1 },
		{ x1, y2, z2 },
		{ x1, y2, z1 },
		{ x1, y1, z2 },
		{ x1, y1, z1 },
		{ x2, y1, z2 },
		{ x2, y1, z1 },
	};

	render_mod_strip(cube_vertices_part1, ARRAY_SIZE(cube_vertices_part1),
			 PVR_MODIFIER_OTHER_POLY);
	render_mod_strip(cube_vertices_part2, ARRAY_SIZE(cube_vertices_part2),
			 PVR_MODIFIER_INCLUDE_LAST_POLY);
}

static void pvr_render_modifier_volumes(void)
{
	int16_t x1, y1, x2, y2, tilex1, tiley1, tilex2, tiley2;
	unsigned int i;
	float z, newz;

	pvr_list_begin(PVR_LIST_TR_MOD);

	/* During the scene the game may change the render area a few times.
	 * For each change, render a modifier volume as a rectangular cuboid
	 * whose X/Y coordinates delimitate the render area, and the Z
	 * coordinates deliminate the start and end depth of the render area.
	 * Those volumes are then rendered as "exclude" modifiers, and an
	 * "include" modifier plane is rendered on top. The result is that only
	 * pixels inside those volumes will be rendered, anything outside will
	 * be clipped.
	 * Note that in theory we should use PVR_MODIFIER_EXCLUDE_LAST_POLY on
	 * the last polygon of each cuboid; however doing so will cause weird
	 * graphical glitches, and for a reason beyond me, it works without it.
	 */

	for (i = 0; i < pvr.nb_clips; i++) {
		if (i < pvr.nb_clips - 1)
			newz = get_zvalue(pvr.clips[i + 1].zoffset);
		else
			newz = get_zvalue(pvr.zoffset++);

		x1 = pvr.clips[i].x1;
		x2 = pvr.clips[i].x2;
		y1 = pvr.clips[i].y1;
		y2 = pvr.clips[i].y2;
		tilex1 = x1 & -32;
		tiley1 = y1 & -32;
		tilex2 = (x2 + 31) & -32;
		tiley2 = (y2 + 31) & -32;
		z = get_zvalue(pvr.clips[i].zoffset);

		if (x1 != tilex1)
			render_mod_cube(tilex1, tiley1, z, x1, tiley2, newz);
		if (x2 != tilex2)
			render_mod_cube(x2, tiley1, z, tilex2, tiley2, newz);
		if (y1 != tiley1)
			render_mod_cube(tilex1, tiley1, z, tilex2, y1, newz);
		if (y2 != tiley2)
			render_mod_cube(tilex1, y2, z, tilex2, tiley2, newz);
	}

	pvr_list_finish();
}

/* XMTRX IS SHARED WITH THE CODE GENERATOR.
 *
 * fgl keeps the GTE's rotation matrix in the FPU back bank and only reloads it
 * when its generation counter moves (gte_rtp.S, `xmtrx_key`/`xmtrx_serial`),
 * and Lightning does the same under OPT_SH4_USE_MATRIX.  Either way the
 * renderer's own polygon matrix would overwrite a matrix the GTE still
 * believes is loaded -- so it is loaded around the rendering and the guest's
 * is put back afterwards, rather than left in place from `dc_vout_set_mode`. */
/* Nested: GPUdmaChain() holds the renderer matrix over a whole chain
 * (DIRECT_GP0 draws from do_cmd_list), and renderer_flush_queues() or
 * do_cmd_list() inside it must not save the renderer's own matrix as the
 * guest's. */

static void matrix_save(void)
{
	if (OPT_SH4_USE_MATRIX && matrix_depth++ == 0) {
		mat_store(&matrix_bak);
		mat_load_default();
	}
}

static void matrix_restore(void)
{
	if (OPT_SH4_USE_MATRIX && --matrix_depth == 0)
		mat_load(&matrix_bak);
}

void renderer_batch_begin(void)
{
	if (DRAW_IN_LIST) {
		matrix_save();
		if (DIRECT_GP0)
			draw_direct_update();
		in_batch = true;
	}
}

/* GPUdmaChain()'s inner loop: draws the nodes that hold exactly one polygon or
 * rectangle, which is nearly all of them, without the per-node work of
 * do_cmd_list(). Returns the address of the first node that is anything else, or
 * the end mark. The GPU time adds up as it does there. Only between
 * renderer_batch_begin() and renderer_batch_end(). */
__attribute__((section(".text.gpuchain")))
uint32_t renderer_fast_chain(uint32_t *rambase, uint32_t addr,
			     int *cycles_sum, int *cycles_last)
{
	uint32_t loop_addr = addr;
	unsigned int count = 0, loop_count = 32;
	int sum = *cycles_sum + *cycles_last, last = *cycles_last;
	const uint32_t *page_word = NULL, *last_page_word = NULL;

	if (!DIRECT_GP0 || FLOOR_TEST || !FAST_POLY || !draw_direct)
		return addr;

	do {
		const uint32_t *node = rambase + (addr & 0x1fffff) / 4;
		uint32_t head = node[0], len = head >> 24, next = head & 0xffffff, cmd;

		__builtin_prefetch(rambase + (next & 0x1fffff) / 4);

		if (len) {
			cmd = node[1] >> 24;
			if (cmd - 0x20 >= 0x60 || cmd_lengths[cmd] + 1u != len)
				break;

			if (likely((cmd & 0xe0) == 0x20)) {
				last = poly_gput[(cmd >> 2) & 5];
				if (unlikely(cmd & 0x02)) {
					pvr_set_poly_page(page_word);
					page_word = NULL;
					process_gpu_command((const union PacketBuffer *)&node[1],
							    cmd, 0, false);
				} else if (!fast_poly(&node[1], cmd)) {
					process_gpu_command((const union PacketBuffer *)&node[1],
							    cmd, 0, true);
				}
				if (cmd & 0x04)
					page_word = last_page_word = poly_page_word(&node[1], cmd);
			} else if ((cmd & 0xf8) == 0x60 || (cmd & 0xf8) == 0x70
				   || (cmd & 0xf8) == 0x78) {
				if (cmd >= 0x78)
					last = gput_sprite(16, 16);
				else if (cmd >= 0x70)
					last = gput_sprite(8, 8);
				else if (cmd & 0x04)
					last = gput_sprite(node[4] & 0xffff, node[4] >> 16);
				else
					last = gput_sprite(node[3] & 0xffff, node[3] >> 16);
				pvr_set_poly_page(page_word);
				page_word = NULL;
				process_gpu_command((const union PacketBuffer *)&node[1],
						    cmd, 0, false);
			} else {
				break;	/* lines and dots */
			}
			sum += 5 + len + last;
		}
		sum += 10;

		addr = next;
		if (unlikely(addr == loop_addr)) {
			addr = 0xffffff;	/* the list goes round in circles */
			break;
		}
		if (unlikely(++count == loop_count)) {
			loop_addr = addr;
			loop_count *= 2;
		}
	} while (!(addr & 0x800000));

	if (last_page_word) {
		pvr_set_poly_page(page_word);
		pvr.new_gp1 = (pvr.new_gp1 & ~0x1ff) | ((*last_page_word >> 16) & 0x1ff);
		/* do_cmd_buffer() skips a GP0 e1 that changes nothing */
		gpu.ex_regs[1] = (gpu.ex_regs[1] & ~0x1ff) | (pvr.new_gp1 & 0x1ff);
	}

	*cycles_sum = sum - last;
	*cycles_last = last;
	return addr;
}

void renderer_batch_end(void)
{
	in_batch = false;
	if (DRAW_IN_LIST)
		matrix_restore();
}


void hw_render_stop(void)
{
	bool overpaint;

	matrix_save();

	process_gpu_commands();

	if (unlikely(pvr.new_frame))
		pvr_start_scene(WITH_HYBRID_RENDERING ? PVR_LIST_OP_POLY : PVR_LIST_TR_POLY);

	if (WITH_HYBRID_RENDERING) {
		/* The OP list is the one that's open */
		pvr_render_outlines();
		pvr_list_finish();

		pvr_set_list(PVR_LIST_TR_POLY);
		polybuf_render_from_end();
	}

	if (!WITH_24BPP) {
		overpaint = pvr.start_x == pvr.view_x
			&& pvr.start_y == pvr.view_y;
		vid_set_dithering(!overpaint);

		if (overpaint) {
			/* We'll most likely render the FB with different clip
			 * parameters, so we need to send dummy polys to avoid
			 * glitches. */
			if (WITH_CLIPPING)
				pvr_avoid_tile_clip_glitch();

			pvr_render_fb();

			if (WITH_CLIPPING)
				pvr.old_flags |= POLY_NOCLIP;
		}
	}

	/* Closing the TR list will reset the tile clip parameters, so we
	 * need to send a dummy poly to avoid glitches. */
	if (WITH_CLIPPING)
		pvr_avoid_tile_clip_glitch();

	pvr_list_finish();

	if (pvr.has_bg)
		pvr_load_bg();

	if (!WITH_HYBRID_RENDERING) {
		pvr_list_begin(PVR_LIST_OP_POLY);
		pvr_render_outlines();
		pvr_list_finish();
	} else if (likely(pvr.polybuf_cnt_start || pvr.pt_cnt)) {
		pvr_set_list(PVR_LIST_PT_POLY);
		pvr_reset_tile_clip();
		polybuf_render_from_start();
		pt_buf_render();
		pvr_list_finish();
	}

	if (WITH_CLIPPING && pvr.nb_clips)
		pvr_render_modifier_volumes();

	pvr_scene_finish();

	/* Discard any textures covered by the draw area */
	pvr_update_caches(pvr.start_x, pvr.start_y,
			  gpu.screen.hres, gpu.screen.vres, true);

	pvr.start_x = pvr.view_x;
	pvr.start_y = pvr.view_y;
	pvr.draw_offt_x = pvr.draw_dx - pvr.start_x + gpu.screen.x;
	pvr.draw_offt_y = pvr.draw_dy - pvr.start_y + gpu.screen.y;
	ft_quick_update_window();

	matrix_restore();
}

void renderer_flush_queues(void)
{
	matrix_save();

	process_gpu_commands();

	matrix_restore();
}
