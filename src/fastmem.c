// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bloom!
 *
 * Copyright (C) 2026 Paul Cercueil <paul@crapouillou.net>
 */

#include <string.h>
#include <sh4zam/shz_mem.h>

void *bloom_memcpy(void *dst, const void *src, size_t n)
{
	return shz_memcpy(dst, src, n);
}

void *bloom_memset(void *dst, int ch, size_t n)
{
	return shz_memset(dst, ch, n);
}

__attribute__((alias("bloom_memcpy")))
void *memcpy(void *dst, const void *src, size_t n);

__attribute__((alias("bloom_memset")))
void *memset(void *dst, int ch, size_t n);
