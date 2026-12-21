/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MM_MEMCOMP_LOAD_H
#define _MM_MEMCOMP_LOAD_H

/* A slot guard protects lifetime; T separately protects mutable payloads. */
static inline int mc16_load_page(struct memcomp_ref *ref, void *dst)
{
	struct scatterlist input[2];
	struct mc16_view view;
	unsigned long word;
	unsigned int state;
	u32 bytes;
	int ret;

	if (!ref->slot || !dst)
		return -EINVAL;
	mutex_lock(memcomp_lock_of(ref->token));
	if (!mc16_view_locked(ref, &view) || !mc16_flags_valid(*view.flags)) {
		ret = -EIO;
		goto out;
	}
	if (*mc16_shadow_ptr(ref) == MC16_SHADOW_PUBLISHING) {
		ret = -EAGAIN;
		goto out;
	}
	if (*view.flags & MC16_F_REFRESH_PENDING) {
		ret = -EAGAIN;
		goto out;
	}
	state = mc16_flags_state(*view.flags);
	if (state == MC16_PENDING) {
		ret = -EAGAIN;
		goto out;
	}
	if (!mc16_payload_length_decode(state, *view.length, &bytes)) {
		ret = -EIO;
		goto out;
	}
	*view.flags |= MC16_F_REFERENCED;
	word = *view.word;
	if (state == MC16_SAMEFILL) {
		mutex_unlock(memcomp_lock_of(ref->token));
		memset_l(dst, word, PAGE_SIZE / sizeof(unsigned long));
		return 0;
	}
	if (state != MC16_STORED || !word) {
		ret = -EIO;
		goto out;
	}
	/* Refresh cannot free this handle while T is held. */
	zs_obj_read_sg_begin(memcomp_pools[0], word, input, bytes);
	ret = memcomp_decompress_payload(input, bytes, dst);
	zs_obj_read_sg_end(memcomp_pools[0], word);
out:
	mutex_unlock(memcomp_lock_of(ref->token));
	return ret;
}
#endif /* _MM_MEMCOMP_LOAD_H */
