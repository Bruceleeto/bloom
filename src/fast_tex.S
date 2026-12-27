! Fast textured polygon (GP0 24-3f, opaque, 4bpp/8bpp) in SH-4 assembly.
! bool fast_tex_asm(const uint32_t *buf /*r4*/, uint32_t cmd /*r5*/)
! Same checks, state changes and TA bytes as fast_tex_c() in pvr.c. Anything it
! does not handle (texture upload needed) jumps to fast_tex_c() with r4/r5 untouched and no state changed.
! A codebook cache miss or a clip toggle goes to fast_tex_fix_*(), which put it right and call back.
! Checked in the SH4-timing lab: every TA record it writes matches the C path.
! Polygons that are bright, or that belong in the PT list, are written to pt_buf
! by the second half (.Lbuf).
! Layout it relies on is asserted next to struct ft_ctx in pvr.c.

	.set	P_ZOFF, 8
	.set	P_DX1, 12
	.set	P_DY1, 14
	.set	P_DX2, 16
	.set	P_DY2, 18
	.set	P_OX, 24
	.set	P_OY, 26
	.set	P_BITS, 36
	! struct ft_ctx
	.set	C_PVR, 0
	.set	C_OLD, 4
	.set	C_CBC, 8
	.set	C_CBE, 12
	.set	C_LUT, 16
	.set	C_TMPL, 20
	.set	C_INVAL, 24
	.set	C_BLUT, 28
	.set	C_BUFS, 32
	.set	C_PTBUF, 36
	.set	C_PTHDR, 40
	.set	C_PAGE4, 44
	.set	C_PAGE8, 172

	.macro	BBOX
	add	r8, r1
	mov.l	@r1, r0
	exts.w	r0, r2
	cmp/gt	r2, r10
	bf	1f
	mov	r2, r10
1:	cmp/gt	r11, r2
	bf	1f
	mov	r2, r11
1:	swap.w	r0, r0
	exts.w	r0, r2
	cmp/gt	r2, r12
	bf	1f
	mov	r2, r12
1:	cmp/gt	r13, r2
	bf	1f
	mov	r2, r13
1:	mov.l	@(4, r1), r0
	extu.b	r0, r2
	cmp/hi	r2, r14
	bf	1f
	mov	r2, r14
1:	cmp/hi	r3, r2
	bf	1f
	mov	r2, r3
1:	shlr8	r0
	extu.b	r0, r2
	cmp/hi	r2, r6
	bf	1f
	mov	r2, r6
1:	cmp/hi	r7, r2
	bf	1f
	mov	r2, r7
1:
	.endm

	! one vertex of the quick test: inside the window (x - r10 <= r11, y - r12 <= r13)?
	.macro	QPOS
	mov.l	@r1, r0
	exts.w	r0, r2
	swap.w	r0, r0
	sub	r10, r2
	exts.w	r0, r0
	cmp/hi	r11, r2
	bt/s	.Lq_out
	sub	r12, r0
	cmp/hi	r13, r0
	bt	.Lq_out
	mov.l	@(4, r1), r0
	.endm
	! and its texture coordinates (r0) into the bounds
	.macro	QUV
	extu.b	r0, r2
	shlr8	r0
	cmp/hi	r2, r14
	bf/s	1f
	extu.b	r0, r0
	mov	r2, r14
1:	cmp/hi	r3, r2
	bf	1f
	mov	r2, r3
1:	cmp/hi	r0, r6
	bf	1f
	mov	r0, r6
1:	cmp/hi	r7, r0
	bf	1f
	mov	r0, r7
1:
	.endm

	! colour word in r2 -> 0x00rrggbb through the LUT (r3) into r7; uses r0, r1
	.macro	COLOUR
	extu.b	r2, r0
	mov.b	@(r0, r3), r7
	shlr8	r2
	extu.b	r7, r7
	extu.b	r2, r0
	mov.b	@(r0, r3), r1
	shlr8	r2
	shll16	r7
	extu.b	r1, r1
	extu.b	r2, r0
	shll8	r1
	mov.b	@(r0, r3), r0
	or	r1, r7
	extu.b	r0, r0
	or	r0, r7
	.endm

	! Placed by hot_text.ld, away from the I-cache lines of the rest of the polygon path.
	.section .text.fasttex, "ax"
	.align	2
.Lbail0_a:
	mov.l	.Lcfn_a, r0
	jmp	@r0
	nop
.Lbail_a:
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	mov.l	.Lcfn_a, r0
	jmp	@r0
	nop
	.align	2
.Lcfn_a: .long	_fast_tex_c
	.align	5
	.globl	_fast_tex_asm
_fast_tex_asm:
	mov.l	.Lctx, r1
	mov	r5, r0
	mov.l	@(C_PVR, r1), r1
	mov.l	@(P_BITS, r1), r2
	tst	#2, r0
	bf	.Lbail0_a			! semi-transparent
	mov	r2, r0
	tst	#0x0d, r0		! new_frame | set_mask | check_mask
	bf	.Lbail0_a

	mov.l	r8, @-r15
	mov.l	r9, @-r15
	mov.l	r10, @-r15
	mov.l	r11, @-r15
	mov.l	r12, @-r15
	mov.l	r13, @-r15
	mov.l	r14, @-r15

	mov	r5, r0
	tst	#0x10, r0
	mov	#8, r8			! stride in bytes
	bt	1f
	mov	#12, r8
1:	tst	#0x08, r0
	mov	#3, r9			! vertices
	bt	1f
	mov	#4, r9
1:
	! bright colours: FPUL = the LUT to use for them, 0 if not bright
	tst	#1, r0
	bf	.Lnobright
	mov.l	.Lm7, r10
	mov.l	.Lm8, r11
	tst	#0x10, r0
	mov	#1, r3
	bt	2f
	mov	r9, r3
2:	mov	r4, r1
3:	mov.l	@r1, r2
	mov	r2, r0
	and	r10, r0
	add	r10, r0
	and	r2, r0
	tst	r11, r0
	bf	.Lbright
	dt	r3
	add	r8, r1
	bf	3b
.Lnobright:
	bra	.Lbrdone
	mov	#0, r0
.Lbright:
	mov.l	.Lctx, r1
	mov.l	@(C_BLUT, r1), r0
	tst	r0, r0
	bt	.Lbail_a
.Lbrdone:
	lds	r0, fpul

	! Quick test: every vertex inside ft_quick's window (draw area, and small
	! enough that the polygon can't be one the GPU drops). Else the full bounds.
	mov.l	.Lquick_a, r2
	mov	r4, r1
	mov.l	@r2, r10
	add	#4, r1
	mov.l	@(4, r2), r11
	mov.l	@(8, r2), r12
	mov.l	@(12, r2), r13
	QPOS
	extu.b	r0, r14
	add	r8, r1
	shlr8	r0
	mov	r14, r3
	extu.b	r0, r6
	mov	r6, r7
	QPOS
	QUV
	add	r8, r1
	QPOS
	QUV
	mov	r9, r0
	cmp/eq	#4, r0
	bf/s	.Lq_in
	add	r8, r1
	QPOS
	QUV
.Lq_in:
	bra	.Lnoclip
	nop
	.align	2
.Lquick_a: .long _ft_quick
.Lq_out:
	! bounding boxes
	mov	r4, r1
	add	#4, r1
	mov.l	@r1, r0
	exts.w	r0, r10
	mov	r10, r11
	swap.w	r0, r0
	exts.w	r0, r12
	mov	r12, r13
	mov.l	@(4, r1), r0
	extu.b	r0, r14
	mov	r14, r3
	shlr8	r0
	extu.b	r0, r6
	mov	r6, r7
	BBOX
	BBOX
	mov	r9, r0
	cmp/eq	#4, r0
	bf	.Lbbdone
	BBOX
.Lbbdone:
	mov	r11, r0
	sub	r10, r0
	mov.w	.L1024, r2
	cmp/ge	r2, r0
	bt	.Ldrop_b
	mov	r13, r0
	sub	r12, r0
	mov.w	.L512, r2
	cmp/ge	r2, r0
	bt	.Ldrop_b

	bra	.Lclip
	nop
.Ldrop_b:
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	rts
	mov	#1, r0
.Lbail_b:
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	mov.l	.Lcfn_b, r0
	jmp	@r0
	nop
	.align	1
.L1024:	.word	1024
.L512:	.word	512
	.align	2
.Lctx:	.long	_ft_ctx
.Lm7:	.long	0x007f7f7f
.Lm8:	.long	0x00808080
.Lcfn_b: .long	_fast_tex_c
.Lclip:
	! draw-area test
	mov.l	.Lctx_c, r1
	mov.l	@(C_PVR, r1), r1
	mov.w	@(P_OX, r1), r0
	add	r0, r10
	add	r0, r11
	mov.w	@(P_OY, r1), r0
	add	r0, r12
	add	r0, r13
	exts.w	r10, r0
	cmp/eq	r0, r10
	bf	.Lbail_b
	exts.w	r11, r0
	cmp/eq	r0, r11
	bf	.Lbail_b
	exts.w	r12, r0
	cmp/eq	r0, r12
	bf	.Lbail_b
	exts.w	r13, r0
	cmp/eq	r0, r13
	bf	.Lbail_b
	mov.l	@(P_BITS, r1), r0
	tst	#0x10, r0
	bt	.Lnoclip
	mov.w	@(P_DX1, r1), r0
	cmp/gt	r10, r0
	bt	.Lbail_b
	mov.w	@(P_DX2, r1), r0
	cmp/gt	r0, r11
	bt	.Lbail_b
	mov.w	@(P_DY1, r1), r0
	cmp/gt	r12, r0
	bt	.Lbail_b
	mov.w	@(P_DY2, r1), r0
	cmp/gt	r0, r13
	bt	.Lbail_b
.Lnoclip:
	! Same texture page and palette as the last polygon? (4bpp only; the C side
	! clears the key when anything it depends on changes)
	mov	r4, r0
	add	r8, r0
	mov.l	@(8, r0), r2
	mov.l	@(8, r4), r0
	shlr16	r2
	mov.l	.Lquick_c, r1
	xtrct	r2, r0			! page word << 16 | palette word
	mov.l	@(16, r1), r2
	cmp/eq	r0, r2
	bf/s	.Lnewpage
	mov	#0, r10
	mov.l	@(20, r1), r12
	mov	#0, r11
	mov.l	@(8, r12), r13		! vq
	tst	r13, r13
	bf	.Lmask
.Lbail_c:
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	mov.l	.Lcfn_c, r0
	jmp	@r0
	nop
	.align	2
.Lquick_c: .long _ft_quick
.Lctx_c: .long	_ft_ctx
.Lcfn_c: .long	_fast_tex_c

	! block mask (r1 low, r2 high): 4 blocks across, 16 rows; max is exclusive
.Lmask:
	mov	#-6, r0
	mov	r14, r1
	add	#-1, r3
	shad	r0, r1			! first column
	add	#-1, r7
	shad	r0, r3			! last column
	mov	#-4, r0
	shad	r0, r6
	shad	r0, r7
	shll2	r6			! first row * 4
	mov	r1, r0
	shll2	r7			! last row * 4
	add	r6, r0
	mov	r3, r2
	add	r7, r2
	cmp/eq	r0, r2
	bf/s	.Lmanyblk
	mov	#1, r1
	shld	r0, r1
	tst	#32, r0
	bt/s	.Lbmdone
	mov	#0, r2
	mov	r1, r2
	bra	.Lbmdone
	mov	#0, r1
.Lmanyblk:
	mov	r0, r2
	sub	r6, r2			! first column
	cmp/ge	r2, r3
	bf	.Lbm0
	cmp/ge	r6, r7
	bf	.Lbm0
	shld	r2, r1
	mov	#2, r14
	shld	r3, r14
	mov.l	.L1111, r0
	sub	r1, r14			! columns
	mul.l	r0, r14
	mov	r7, r0
	and	#31, r0
	add	#-28, r0
	mov	#-1, r3
	shld	r0, r3			! up to the last row
	mov	r6, r0
	xor	r7, r0
	tst	#32, r0
	sts	macl, r1
	bf	.Lbmtwo
	mov	r6, r0
	shld	r6, r1
	tst	#32, r0
	and	r3, r1
	bt/s	.Lbmdone
	mov	#0, r2
	mov	r1, r2
	bra	.Lbmdone
	mov	#0, r1
.Lbmtwo:				! rows on both sides of the middle
	mov	r1, r2
	and	r3, r2
	bra	.Lbmdone
	shld	r6, r1
.Lbm0:
	mov	#0, r1
	mov	#0, r2
.Lbmdone:
	mov.l	@(12, r12), r0
	mov.l	@(16, r12), r3
	not	r0, r0
	tst	r1, r0
	bf	.Lbail_c2		! blocks to load
	not	r3, r3
	tst	r2, r3
	bf	.Lbail_c2
	mov.l	.Lquick_d, r3
	mov.l	@(24, r3), r0
	mov.l	@(28, r3), r14		! voffset
	extu.w	r0, r3
	lds	r0, macl		! negative: CB_HAS_TR
	cmp/pz	r0
	add	r3, r13			! tex
	bf	.Lpt
	bra	.Lready
	sts	fpul, r0
.Lpt:
	bra	.Lbuf
	nop
.Lbail_c2:
	bra	.Lbail_c
	nop
	.align	2
.L1111:	.long	0x11111111
.Lquick_d: .long _ft_quick

	! texture page, then the codebook: fills in ft_quick (r0 = key)
.Lnewpage:
	mov.l	r0, @-r15		! key
	shlr16	r0
	mov	r0, r1
	shll	r0
	shlr8	r0
	and	#3, r0			! bpp
	mov	#31, r2
	and	r2, r1			! page id
	cmp/eq	#0, r0
	bt	.L4bpp
	cmp/eq	#1, r0
	bf	.Lbail_e
	! 8bpp: 128 texels per page
	mov	r14, r0
	shll	r0
	shlr8	r0			! offt = umin >> 7
	mov	r3, r2
	add	#-1, r2
	extu.w	r2, r2
	shll	r2
	shlr8	r2
	cmp/eq	r0, r2
	bf	.Lbail_e
	add	r0, r1
	mov	#31, r2
	and	r2, r1
	mov	r0, r11
	shll8	r11
	shlr	r11			! usub = offt << 7
	sub	r11, r14
	shll	r14
	sub	r11, r3
	shll	r3
	mov	#1, r10			! ushift
	mov	#-1, r0
	mov.l	r0, @r15		! the page depends on u: no key
	mov.w	.Lpg8, r0
	bra	.Lpage
	shll2	r1
.Lbail_e:
	bra	.Lbail_c
	add	#4, r15
	.align	1
.Lpg8:	.word	C_PAGE8
.L4bpp:
	mov	#0, r11
	mov	#C_PAGE4, r0
	shll2	r1
.Lpage:
	mov.l	.Lctx_d, r2
	add	r2, r0
	mov.l	@(r0, r1), r12		! page
	mov.l	@(8, r12), r13		! vq
	tst	r13, r13
	bt	.Lbail_e
	mov.w	@(10, r4), r0
	mov.w	.L7fff, r2
	and	r2, r0
	mov	r0, r2			! clut
	mov	r0, r1			! as cb_slot()
	shlr2	r1
	add	r1, r0
	shlr2	r1
	add	r1, r0
	mov	r12, r1
	shlr2	r1
	shlr2	r1
	add	r1, r0
	extu.b	r0, r0			! 256 entries
	mov	r0, r1
	add	r0, r1
	add	r0, r1
	shll2	r1
	mov.l	.Lctx_d, r0
	mov.l	@(C_CBC, r0), r0
	add	r0, r1
	mov.l	@r1, r0
	cmp/eq	r0, r12
	bf	.Lcbmiss
	mov.w	@(4, r1), r0
	extu.w	r0, r0
	cmp/eq	r0, r2
	bf	.Lcbmiss
	mov.l	r3, @-r15
	mov.l	.Lctx_d, r3
	mov.l	@(C_INVAL, r3), r0
	mov.w	@r0, r2
	mov.w	@(6, r1), r0
	cmp/eq	r0, r2
	bf/s	.Lcbmiss3
	mov.l	@(C_CBE, r3), r0
	mov.w	@r0, r2
	mov.w	@(8, r1), r0
	cmp/eq	r0, r2
	bf	.Lcbmiss3
	mov.w	@(10, r1), r0		! codebook | CB_HAS_TR
	mov.w	.L7fff, r2
	and	r0, r2
	mov	#-31, r3
	shad	r3, r0
	shll16	r0
	shll8	r0			! bit 31 if CB_HAS_TR
	tst	r10, r10
	bf/s	2f
	mov	r2, r1
	mov.w	.L248, r3
	shll8	r2
	bra	3f
	sub	r1, r3			! voffset
2:	mov	#31, r3
	sub	r1, r3
	shll2	r3
	shll2	r3
	shll8	r2
	shll2	r2
	shll	r2
3:	or	r2, r0			! codebook offset
	mov.l	.Lquick_e, r1
	mov.l	r3, @(28, r1)
	mov.l	@r15+, r3
	mov.l	r0, @(24, r1)
	mov.l	r12, @(20, r1)
	mov.l	@r15+, r0
	bra	.Lmask
	mov.l	r0, @(16, r1)
.Lcbmiss3:
	mov.w	@(4, r1), r0
	add	#4, r15
	extu.w	r0, r2
.Lcbmiss:
	add	#4, r15
	mov	r12, r6			! page
	mov	r2, r7			! clut
	mov.l	.Lfixcb, r0
	bra	.Lfix
	nop
.Lbail_d:
	mov.l	.Lfixclip, r0
.Lfix:
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	jmp	@r0
	mov.l	@r15+, r8
	.align	1
.L7fff:	.word	0x7fff
.L248:	.word	248
	.align	2
.Lctx_d: .long	_ft_ctx
.Lquick_e: .long _ft_quick
.Lfixcb: .long	_fast_tex_fix_cb
.Lfixclip: .long _fast_tex_fix_clip
.Lto_buf:
	bra	.Lbuf
	nop
.Lready:
	tst	r0, r0
	bf	.Lto_buf		! bright
	mov	r5, r0
	and	#8, r0
	shll2	r0
	mov.w	.L90, r3
	or	r0, r3			! flags
	mov.l	.Lctx_e, r6
	mov.l	@(C_OLD, r6), r6
	mov.w	@(2, r6), r0
	extu.w	r0, r7			! old flags
	xor	r3, r0
	tst	#0x80, r0
	bf	.Lbail_d2			! clip state toggles: C handles it

	bra	1f
	nop
.Lbail_d2:
	bra	.Lbail_d
	nop
1:
	! ---- committed ----
	mov.l	@(20, r12), r0
	or	r1, r0
	mov.l	r0, @(20, r12)
	mov.l	@(24, r12), r0
	or	r2, r0
	mov.l	r0, @(24, r12)
	mov.l	.Lctx_e, r1
	mov.l	@(C_PVR, r1), r1
	mov.l	@(P_ZOFF, r1), r0
	mov	r0, r2
	add	#1, r2
	mov.l	r2, @(P_ZOFF, r1)
	extu.w	r0, r0
	shll8	r0
	mov.l	.Lzbase, r12
	add	r0, r12			! z
	mov.l	.Ldr_e, r1
	mov.l	@r1, r2			! sq

	mov.b	@r6, r0
	tst	r0, r0
	bt	.Lhdr
	cmp/eq	r7, r3
	bf	.Lhdr
	mov.l	@(4, r6), r0
	cmp/eq	r0, r13
	bt	.Lnohdr
.Lhdr:
	mov	#1, r0
	mov.b	r0, @r6
	mov	r3, r0
	mov.w	r0, @(2, r6)
	mov.l	r13, @(4, r6)
	mov	#32, r0
	xor	r0, r2
	mov.l	.Lctx_e, r1
	mov.l	@(C_TMPL, r1), r1
	mov.l	@r1, r0
	mov.l	r0, @r2
	mov.l	@(4, r1), r0
	mov.l	r0, @(4, r2)
	mov.l	@(8, r1), r0
	tst	r10, r10
	bt	1f
	mov	#-9, r7
	and	r7, r0			! 8bpp: u size 512
1:	mov.l	r0, @(8, r2)
	mov	r13, r0
	shll8	r0
	shll	r0
	shlr8	r0
	shlr2	r0
	shlr2	r0
	mov.l	.L44, r7
	or	r7, r0
	mov.l	r0, @(12, r2)
	mov.l	@(16, r1), r0
	mov.l	r0, @(16, r2)
	mov.l	@(20, r1), r0
	mov.l	r0, @(20, r2)
	mov.l	@(24, r1), r0
	mov.l	r0, @(24, r2)
	mov.l	@(28, r1), r0
	mov.l	r0, @(28, r2)
	pref	@r2
.Lnohdr:
	! the fields every vertex shares, in both queues
	mov.l	.Lvtx, r0
	mov	#0, r1
	mov	#32, r7
	mov.l	r0, @r2
	mov.l	r12, @(12, r2)
	mov.l	r1, @(28, r2)
	xor	r7, r2
	mov.l	r0, @r2
	mov.l	r12, @(12, r2)
	mov.l	r1, @(28, r2)
	xor	r7, r2
	mov	r2, r6			! sq

	mov.l	.Lctx_e, r3
	mov.l	@(C_PVR, r3), r1
	mov.w	@(P_OX, r1), r0
	mov	r0, r12
	mov.w	@(P_OY, r1), r0
	mov	r0, r13
	mov.l	.Lfoffp, r1
	fmov.s	@r1+, fr4
	fmov.s	@r1, fr5
	mov.l	@(C_LUT, r3), r3
	mov.l	.Lwhite, r7
	mov	r5, r0
	tst	#1, r0
	bf	.Lraw
	tst	#0x10, r0
	bf	.Lmulti
	mov.l	@r4, r2
	COLOUR
.Lraw:
	mov.l	r7, @(24, r6)		! one colour: put it in both queues
	mov	#32, r3
	xor	r3, r6
	mov.l	r7, @(24, r6)
	xor	r3, r6
	bra	.Lfloop
	add	#4, r4
	.align	1
.L90:	.word	0x0090
	.align	2
.Lctx_e: .long	_ft_ctx
.Lzbase: .long	0x3e800000
.Ldr_e:	.long	_pvr_dr_addr
.L44:	.long	0x44000000
.Lvtx:	.long	0xe0000000
.Lfoffp: .long	.Lfoff
.Lwhite: .long	0x00ffffff
	.align	5
.Lfloop:
	mov.l	@r4, r0
	mov.l	@(4, r4), r2
	exts.w	r0, r1
	add	r12, r1
	swap.w	r0, r0
	lds	r1, fpul
	exts.w	r0, r0
	float	fpul, fr0
	add	r13, r0
	lds	r0, fpul
	extu.b	r2, r1
	float	fpul, fr1
	sub	r11, r1
	shld	r10, r1
	lds	r1, fpul
	shlr8	r2
	float	fpul, fr2
	extu.b	r2, r2
	add	r14, r2
	lds	r2, fpul
	xor	r3, r6
	float	fpul, fr3
	add	r8, r4
	mov	r6, r1
	ftrv	xmtrx, fv0
	dt	r9
	bf/s	2f
	add	#24, r1
	mov.l	.Leol, r0
	mov.l	r0, @r6
2:	fadd	fr5, fr3
	fadd	fr4, fr2
	tst	r9, r9
	fmov.s	fr3, @-r1
	fmov.s	fr2, @-r1
	add	#-4, r1
	fmov.s	fr1, @-r1
	fmov.s	fr0, @-r1
	bf/s	.Lfloop
	pref	@r6
.Lvdone:
	mov.l	.Ldr, r1
	mov.l	r6, @r1
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	rts
	mov	#1, r0
	.align	2
.Lmulti:
	mov.l	@r4+, r2
	COLOUR
	mov.l	@r4, r0
	mov.l	@(4, r4), r2
	exts.w	r0, r1
	add	r12, r1
	swap.w	r0, r0
	lds	r1, fpul
	exts.w	r0, r0
	float	fpul, fr0
	add	r13, r0
	lds	r0, fpul
	extu.b	r2, r1
	float	fpul, fr1
	sub	r11, r1
	shld	r10, r1
	lds	r1, fpul
	shlr8	r2
	float	fpul, fr2
	extu.b	r2, r2
	add	r14, r2
	lds	r2, fpul
	mov	#32, r0
	xor	r0, r6
	float	fpul, fr3
	add	r8, r4
	mov	r6, r1
	ftrv	xmtrx, fv0
	dt	r9
	bf/s	2f
	add	#-4, r4
	mov.l	.Leol, r0
	mov.l	r0, @r6
2:	add	#28, r1
	fadd	fr5, fr3
	mov.l	r7, @-r1
	fadd	fr4, fr2
	tst	r9, r9
	fmov.s	fr3, @-r1
	fmov.s	fr2, @-r1
	add	#-4, r1
	fmov.s	fr1, @-r1
	fmov.s	fr0, @-r1
	bf/s	.Lmulti
	pref	@r6
	bra	.Lvdone
	nop

	.align	2
.Ldr:	.long	_pvr_dr_addr
.Leol:	.long	0xf0000000
.Lfoff:	.float	0.00048828125		! 1/2048
	.float	0.000030517578125	! 1/32768

	! ---- polygons that go through pt_buf ----
	! r1/r2 block mask, r4 buf, r5 cmd, r8 stride, r9 vertices, r10 ushift,
	! r11 usub, r12 page, r13 tex, r14 voffset, macl < 0: PT list,
	! fpul: bright LUT or 0
	.align	2
.Lbuf:
	mov.l	.Lctx_f, r6
	mov.l	@(C_BUFS, r6), r7
	mov.l	@r7, r0
	mov.l	@(4, r7), r3
	cmp/eq	r3, r0
	bt	.Lbail_f			! polybuf full
	mov.l	@(8, r7), r0
	add	#10, r0
	mov.l	@(12, r7), r3
	cmp/hi	r3, r0
	bt	.Lbail_f			! pt_buf full

	! ---- committed ----
	mov.l	@(20, r12), r0
	or	r1, r0
	mov.l	r0, @(20, r12)
	mov.l	@(24, r12), r0
	or	r2, r0
	mov.l	r0, @(24, r12)
	mov.l	@(C_PVR, r6), r1
	sts	fpul, r3
	mov.l	@(P_ZOFF, r1), r0
	mov	r0, r2
	add	#1, r2
	tst	r3, r3
	bt	1f
	add	#1, r2			! the additive pass has its own
1:	mov.l	r2, @(P_ZOFF, r1)
	extu.w	r0, r0
	shll8	r0
	mov.l	.Lzbase_f, r12
	add	r0, r12			! z

	mov	r10, r0
	shll8	r0
	or	r9, r0			! info
	mov.l	r3, @-r15		! bright
	mov.l	r12, @-r15
	mov.l	r13, @-r15
	mov.l	@(C_PTBUF, r6), r1
	sts	macl, r3
	cmp/pz	r3
	bt	.Lb_op

	mov.w	.L200, r3
	or	r3, r0
	mov.l	r0, @-r15
	lds	r12, fpul
	fsts	fpul, fr6
	mov.l	@(8, r7), r3		! pt_cnt
	mov	r3, r0
	shll2	r0
	shll2	r0
	shll	r0
	add	r0, r1
	tst	r3, r3
	bt	.Lb_hdr
	mov.l	@(16, r7), r0
	cmp/eq	r0, r13
	bt	.Lb_nohdr
.Lb_hdr:
	mov.l	r13, @(16, r7)
	mov	r10, r0
	shll2	r0
	shll2	r0
	shll	r0
	mov.l	@(C_PTHDR, r6), r2
	add	r0, r2
	mov.l	@r2, r0
	movca.l	r0, @r1
	mov.l	@(4, r2), r0
	mov.l	r0, @(4, r1)
	mov.l	@(8, r2), r0
	mov.l	r0, @(8, r1)
	mov	r13, r0
	shll8	r0
	shll	r0
	shlr8	r0
	shlr2	r0
	shlr2	r0
	mov.l	.L44_f, r12
	or	r12, r0
	mov.l	r0, @(12, r1)
	mov.l	@(16, r2), r0
	mov.l	r0, @(16, r1)
	mov.l	@(20, r2), r0
	mov.l	r0, @(20, r1)
	mov.l	@(24, r2), r0
	mov.l	r0, @(24, r1)
	mov.l	@(28, r2), r0
	mov.l	r0, @(28, r1)
	add	#32, r1
	add	#1, r3
.Lb_nohdr:
	add	r9, r3
	bra	.Lb_setup
	mov.l	r3, @(8, r7)
.Lbail_f:
	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	mov.l	.Lcfn_f, r0
	jmp	@r0
	nop
	.align	1
.L200:	.word	0x0200
	.align	2
.Lctx_f: .long	_ft_ctx
.Lcfn_f: .long	_fast_tex_c
.Lzbase_f: .long 0x3e800000
.L44_f:	.long	0x44000000

.Lb_op:	! bright for the OP list: the vertices of the additive pass, z one step up
	mov.l	r0, @-r15
	mov	#1, r0
	shll8	r0
	add	r0, r12
	lds	r12, fpul
	fsts	fpul, fr6
	mov.l	@(12, r7), r0
	sub	r9, r0
	shll2	r0
	shll2	r0
	shll	r0
	add	r0, r1
.Lb_setup:
	mov.l	r1, @-r15
	mov	r1, r6
	mov.l	.Lctx_g, r3
	mov.l	@(C_PVR, r3), r1
	mov.w	@(P_OX, r1), r0
	mov	r0, r12
	mov.w	@(P_OY, r1), r0
	mov	r0, r13
	mov.l	.Lfoffp_g, r1
	fmov.s	@r1+, fr4
	fmov.s	@r1, fr5
	mov.l	@(16, r15), r0
	mov.l	@(C_LUT, r3), r3
	tst	r0, r0
	bt	1f
	mov	r0, r3
1:	mov.l	.Lwhite_g, r7
	mov	r5, r0
	tst	#1, r0
	bf/s	.Lb_go			! raw
	mov	#0, r5
	tst	#0x10, r0
	bf/s	.Lb_go
	mov	#1, r5
	mov.l	@r4, r2
	COLOUR
	mov	#0, r5
.Lb_go:
	add	#4, r4
.Lb_loop:
	tst	r5, r5
	bt	1f
	mov	r4, r1
	add	#-4, r1
	mov.l	@r1, r2
	COLOUR
1:	mov.l	@r4, r0
	exts.w	r0, r1
	add	r12, r1
	lds	r1, fpul
	swap.w	r0, r0
	float	fpul, fr0
	exts.w	r0, r1
	add	r13, r1
	lds	r1, fpul
	mov.l	@(4, r4), r0
	float	fpul, fr1
	extu.b	r0, r1
	sub	r11, r1
	shld	r10, r1
	lds	r1, fpul
	shlr8	r0
	float	fpul, fr2
	extu.b	r0, r1
	add	r14, r1
	lds	r1, fpul
	dt	r9
	float	fpul, fr3
	mov.l	.Lvtx_g, r0
	ftrv	xmtrx, fv0
	bf/s	2f
	mov	r6, r1
	mov.l	.Leol_g, r0
2:	movca.l	r0, @r6
	mov	#0, r0
	fadd	fr4, fr2
	add	#32, r1
	fadd	fr5, fr3
	mov.l	r0, @-r1
	mov.l	r7, @-r1
	fmov.s	fr3, @-r1
	fmov.s	fr2, @-r1
	fmov.s	fr6, @-r1
	fmov.s	fr1, @-r1
	fmov.s	fr0, @-r1
	add	#32, r6
	tst	r9, r9
	bf/s	.Lb_loop
	add	r8, r4

	mov.l	@r15+, r4		! first vertex
	mov.l	@r15+, r5		! info
	mov.l	@r15+, r6		! tex
	mov.l	@r15+, r7		! z
	mov.l	@r15+, r0
	tst	r0, r0
	bt	1f
	mov.l	.Lbrfn, r0
	sts.l	pr, @-r15
	jsr	@r0
	nop
	lds.l	@r15+, pr
1:	mov.l	@r15+, r14
	mov.l	@r15+, r13
	mov.l	@r15+, r12
	mov.l	@r15+, r11
	mov.l	@r15+, r10
	mov.l	@r15+, r9
	mov.l	@r15+, r8
	rts
	mov	#1, r0

	.align	2
.Lctx_g: .long	_ft_ctx
.Lfoffp_g: .long .Lfoff
.Lwhite_g: .long 0x00ffffff
.Lvtx_g: .long	0xe0000000
.Leol_g: .long	0xf0000000
.Lbrfn:	.long	_fast_tex_bright_out
