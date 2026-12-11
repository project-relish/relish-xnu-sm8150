/*
 * Copyright (c) 2016 Apple Computer, Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 *
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 *
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */

#include <libkern/crypto/crypto_internal.h>
#include <corecrypto/ccrng.h>
#include <libkern/crypto/rand.h>

#if defined(ARM64_BOARD_CONFIG_SWEET)
/*
 * SWEET has no corecrypto kext, so g_crypto_funcs stays NULL (iOS 26 boot: data abort at
 * g_crypto_funcs->random_kmem_ctx_size_fn from vm_map_store_crypto_init). As in 0013 for
 * xnu-8796: the kmem generator's contract allows a non-cryptographic, lock-free generator, so
 * kmem contexts are SplitMix64 states seeded from early_random(); the only users of
 * crypto_random_generate/uniform are those kmem contexts (vm_map_store.c). cc_rand_generate
 * and random_buf use the kernel PRNG (read_random: the HMAC-SHA256 DRBG of 0014).
 * SplitMix64: Sebastiano Vigna, 2015, public domain, https://prng.di.unimi.it/splitmix64.c
 */
extern void read_random(void *buffer, unsigned int numBytes);	/* bsd/sys/random.h */
extern uint64_t early_random(void);	/* osfmk/kern/misc_protos.h */

struct sweet_kmem_rng {
	uint64_t state;
};

static uint64_t
sweet_kmem_random64(struct sweet_kmem_rng *rng)
{
	uint64_t value = (rng->state += 0x9e3779b97f4a7c15ULL);
	value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
	value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
	return value ^ (value >> 31);
}

int
cc_rand_generate(void *out, size_t outlen)
{
	read_random(out, (unsigned int)outlen);
	return 0;
}

int
random_buf(void *buf, size_t buflen)
{
	return cc_rand_generate(buf, buflen);
}

void
crypto_random_generate(crypto_random_ctx_t ctx, void *random, size_t random_size)
{
	uint8_t *out = random;
	while (random_size) {
		uint64_t v = sweet_kmem_random64(ctx);
		size_t n = random_size < sizeof(v) ? random_size : sizeof(v);
		__builtin_memcpy(out, &v, n);
		out += n;
		random_size -= n;
	}
}

void
crypto_random_uniform(crypto_random_ctx_t ctx, uint64_t bound, uint64_t *random)
{
	if (bound == 0) {
		*random = 0;
		return;
	}
	/* Reject the incomplete residue interval to avoid modulo bias. */
	const uint64_t threshold = -bound % bound;
	uint64_t value;
	do {
		value = sweet_kmem_random64(ctx);
	} while (value < threshold);
	*random = value % bound;
}

size_t
crypto_random_kmem_ctx_size(void)
{
	return sizeof(struct sweet_kmem_rng);
}

void
crypto_random_kmem_init(crypto_random_ctx_t ctx)
{
	((struct sweet_kmem_rng *)ctx)->state = early_random();
}

#else /* !ARM64_BOARD_CONFIG_SWEET */

int
cc_rand_generate(void *out, size_t outlen)
{
	struct ccrng_state *rng_state = NULL;
	int error = -1;

	if (g_crypto_funcs) {
		rng_state = g_crypto_funcs->ccrng_fn(&error);
		if (rng_state != NULL) {
			error = ccrng_generate(rng_state, outlen, out);
		}
	}

	return error;
}

int
random_buf(void *buf, size_t buflen)
{
	return cc_rand_generate(buf, buflen);
}

void
crypto_random_generate(
	crypto_random_ctx_t ctx,
	void *random,
	size_t random_size)
{
	g_crypto_funcs->random_generate_fn(ctx, random, random_size);
}

void
crypto_random_uniform(
	crypto_random_ctx_t ctx,
	uint64_t bound,
	uint64_t *random)
{
	g_crypto_funcs->random_uniform_fn(ctx, bound, random);
}

size_t
crypto_random_kmem_ctx_size(void)
{
	return g_crypto_funcs->random_kmem_ctx_size_fn();
}

void
crypto_random_kmem_init(
	crypto_random_ctx_t ctx)
{
	g_crypto_funcs->random_kmem_init_fn(ctx);
}
#endif /* !ARM64_BOARD_CONFIG_SWEET */
