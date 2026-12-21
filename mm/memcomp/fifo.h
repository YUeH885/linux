/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MM_MEMCOMP_FIFO_H
#define _MM_MEMCOMP_FIFO_H

/*
 * Swap writeback is not enabled in this build, so cluster FIFO tracking is
 * omitted to avoid per-node lock overhead on store/free hot paths.
 */
static inline void
mc16_fifo_transition(struct memcomp_ref *ref, unsigned int old_state,
		     unsigned int new_state)
{
}

static inline void mc16_cache_activate(struct memcomp_ref *ref)
{
	/* Publish initialized slot state before any lookup can take a ref. */
	smp_wmb();
	refcount_set(&ref->slot->refs, 1);
}
#endif /* _MM_MEMCOMP_FIFO_H */
