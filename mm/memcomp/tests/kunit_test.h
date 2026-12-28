/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MM_MEMCOMP_KUNIT_TEST_H
#define _MM_MEMCOMP_KUNIT_TEST_H

#include <kunit/test.h>
#include <linux/random.h>

static void memcomp_fill_pattern(u8 *buf, u32 seed)
{
	unsigned int i;

	for (i = 0; i < PAGE_SIZE; i++)
		buf[i] = (u8)((seed * 37 + (i % 64) * 13 + 1) & 0xff);
}

static void memcomp_fill_incompressible(u8 *buf, u64 seed)
{
	u64 state = seed ? seed : 0x9e3779b97f4a7c15ULL;
	u64 *words = (u64 *)buf;
	unsigned int i;

	for (i = 0; i < PAGE_SIZE / sizeof(u64); i++) {
		/* splitmix64 produces high-entropy incompressible data. */
		state += 0x9e3779b97f4a7c15ULL;
		u64 z = state;

		z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
		z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
		words[i] = z ^ (z >> 31);
	}
}

static void memcomp_kunit_format_softleaf(struct kunit *test)
{
	swp_entry_t entry;
	u16 encoded;
	u32 decoded;

	entry = make_memcomp_entry(42);
	KUNIT_EXPECT_TRUE(test, is_memcomp_entry(entry));
	KUNIT_EXPECT_TRUE(test, softleaf_is_memcomp(entry));
	KUNIT_EXPECT_FALSE(test, softleaf_is_swap(entry));
	KUNIT_EXPECT_FALSE(test, softleaf_has_pfn(entry));
	KUNIT_EXPECT_FALSE(test, softleaf_is_marker(entry));
	KUNIT_EXPECT_EQ(test, swp_offset(entry), 42UL);

	KUNIT_EXPECT_TRUE(test, mc16_payload_length_encode(MC16_SAMEFILL, 0, &encoded));
	KUNIT_EXPECT_TRUE(test, mc16_payload_length_decode(MC16_SAMEFILL, encoded, &decoded));
	KUNIT_EXPECT_EQ(test, decoded, 0U);

	KUNIT_EXPECT_TRUE(test, mc16_payload_length_encode(MC16_STORED, 1, &encoded));
	KUNIT_EXPECT_TRUE(test, mc16_payload_length_decode(MC16_STORED, encoded, &decoded));
	KUNIT_EXPECT_EQ(test, decoded, 1U);

	KUNIT_EXPECT_TRUE(test, mc16_payload_length_encode(MC16_STORED, PAGE_SIZE, &encoded));
	KUNIT_EXPECT_TRUE(test, mc16_payload_length_decode(MC16_STORED, encoded, &decoded));
	KUNIT_EXPECT_EQ(test, decoded, (u32)PAGE_SIZE);
}

static void memcomp_kunit_codec_zsmalloc_roundtrip(struct kunit *test)
{
	struct scatterlist input[2];
	struct page *src_page, *dst_page;
	unsigned long handle = 0;
	unsigned int bytes = 0;
	u8 pool = 0;
	void *src, *dst;
	int ret;

	KUNIT_ASSERT_TRUE(test, memcomp_available());

	src_page = alloc_page(GFP_KERNEL);
	dst_page = alloc_page(GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, src_page);
	KUNIT_ASSERT_NOT_NULL(test, dst_page);
	src = page_address(src_page);
	dst = page_address(dst_page);

	/* 1. Compressible patterned page via crypto_acomp + zsmalloc */
	memcomp_fill_pattern(src, 7);
	memset(dst, 0xaa, PAGE_SIZE);
	ret = memcomp_prepare_payload(src, PAGE_SIZE, page_to_nid(src_page),
				      &bytes, &handle, &pool,
				      MEMCOMP_PAYLOAD_MUST_SUCCEED, false);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_GT(test, bytes, 0U);
	KUNIT_EXPECT_LT(test, bytes, (unsigned int)PAGE_SIZE);
	KUNIT_EXPECT_NE(test, handle, 0UL);

	zs_obj_read_sg_begin(memcomp_pools[pool], handle, input, bytes);
	ret = memcomp_decompress_payload(input, bytes, dst);
	zs_obj_read_sg_end(memcomp_pools[pool], handle);
	memcomp_zs_free(pool, handle);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, memcmp(src, dst, PAGE_SIZE), 0);

	/* 2. Same-filled nonzero page */
	memset_l(src, 0x5a5a5a5a5a5a5a5aUL, PAGE_SIZE / sizeof(unsigned long));
	ret = memcomp_prepare_payload(src, PAGE_SIZE, page_to_nid(src_page),
				      &bytes, &handle, &pool,
				      MEMCOMP_PAYLOAD_MUST_SUCCEED, false);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, bytes, 0U);
	KUNIT_EXPECT_EQ(test, handle, 0x5a5a5a5a5a5a5a5aUL);

	/* 3. All-zero page */
	memset(src, 0, PAGE_SIZE);
	ret = memcomp_prepare_payload(src, PAGE_SIZE, page_to_nid(src_page),
				      &bytes, &handle, &pool,
				      MEMCOMP_PAYLOAD_MUST_SUCCEED, false);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, bytes, 0U);
	KUNIT_EXPECT_EQ(test, handle, 0UL);

	/* 4. Incompressible page: rejected without raw, roundtripped with raw */
	memcomp_fill_incompressible(src, 12345);
	ret = memcomp_prepare_payload(src, PAGE_SIZE, page_to_nid(src_page),
				      &bytes, &handle, &pool,
				      MEMCOMP_PAYLOAD_MUST_SUCCEED, false);
	KUNIT_EXPECT_EQ(test, ret, -E2BIG);

	memset(dst, 0, PAGE_SIZE);
	ret = memcomp_prepare_payload(src, PAGE_SIZE, page_to_nid(src_page),
				      &bytes, &handle, &pool,
				      MEMCOMP_PAYLOAD_MUST_SUCCEED, true);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, bytes, (unsigned int)PAGE_SIZE);
	zs_obj_read_sg_begin(memcomp_pools[pool], handle, input, bytes);
	ret = memcomp_decompress_payload(input, bytes, dst);
	zs_obj_read_sg_end(memcomp_pools[pool], handle);
	memcomp_zs_free(pool, handle);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, memcmp(src, dst, PAGE_SIZE), 0);

	__free_page(dst_page);
	__free_page(src_page);
}

static void memcomp_kunit_anon_lifecycle(struct kunit *test)
{
	struct memcomp_reclaim_ctx *ctx;
	struct memcomp_store_ctx store = { };
	struct memcomp_ref ref = { }, lookup = { };
	struct folio *folio;
	struct page *dst_page;
	unsigned long token = 0;
	unsigned long comp_bytes = 0;
	int mapcount = 0;
	void *src, *dst;
	int ret;

	KUNIT_ASSERT_TRUE(test, memcomp_available());

	folio = folio_alloc(GFP_KERNEL, 0);
	dst_page = alloc_page(GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, folio);
	KUNIT_ASSERT_NOT_NULL(test, dst_page);

	src = folio_address(folio);
	dst = page_address(dst_page);
	memcomp_fill_pattern(src, 99);
	__folio_set_locked(folio);
	__folio_set_swapbacked(folio);

	ret = mc16_anon_reserve(folio, 1, NULL, &token);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_NE(test, token, 0UL);
	folio->swap = make_memcomp_entry(token);

	KUNIT_EXPECT_TRUE(test, memcomp_entry_present(token));
	KUNIT_EXPECT_EQ(test, memcomp_entry_resident(token), 1);

	/* Simulate one mapped PTE taking ownership of the token. */
	KUNIT_ASSERT_TRUE(test, memcomp_entry_get(token));

	ctx = memcomp_reclaim_ctx_get(1, MEMCOMP_RECLAIM_DIRECT);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_TRUE(test, mc16_get(token, &ref));
	ret = mc16_anon_refresh(&ctx, src, 1, &store, &ref);
	if (store.staging)
		memcomp_direct_staging_put(store.staging);
	if (ctx)
		memcomp_reclaim_ctx_put(ctx);
	mc16_ref_put(&ref);
	KUNIT_ASSERT_EQ(test, ret, 0);

	/* Release source folio and publish workingset eviction shadow. */
	KUNIT_ASSERT_TRUE(test, memcomp_release_folio_reclaim(folio, NULL));
	KUNIT_EXPECT_EQ(test, folio->swap.val, 0UL);
	/* Unfreeze so KUnit can release the test folio cleanly. */
	folio_ref_unfreeze(folio, 1);
	folio_unlock(folio);
	folio_put(folio);

	KUNIT_EXPECT_EQ(test, memcomp_entry_resident(token), 0);
	KUNIT_EXPECT_TRUE(test, memcomp_entry_stat(token, &comp_bytes, &mapcount));
	KUNIT_EXPECT_GT(test, comp_bytes, 0UL);
	KUNIT_EXPECT_GE(test, mapcount, 1);

	/* Fault-style load into fresh page and verify byte-for-byte integrity. */
	KUNIT_ASSERT_TRUE(test, mc16_get(token, &lookup));
	memset(dst, 0x55, PAGE_SIZE);
	ret = mc16_load_page(&lookup, dst);
	mc16_ref_put(&lookup);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, memcmp(dst, page_address(dst_page), PAGE_SIZE), 0);
	{
		struct page *check_page = alloc_page(GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, check_page);
		memcomp_fill_pattern(page_address(check_page), 99);
		KUNIT_EXPECT_EQ(test, memcmp(dst, page_address(check_page), PAGE_SIZE), 0);
		__free_page(check_page);
	}

	/* Drop simulated PTE reference and verify retirement. */
	memcomp_invalidate(token);
	KUNIT_EXPECT_FALSE(test, memcomp_entry_present(token));

	__free_page(dst_page);
}

static void memcomp_kunit_shmem_cache_lifecycle(struct kunit *test)
{
	struct memcomp_ref ref = { }, pub = { };
	struct folio *src_folio, *dst_folio;
	unsigned long token = 0;
	u64 zero_before;
	int ret;

	KUNIT_ASSERT_TRUE(test, memcomp_available());

	src_folio = folio_alloc(GFP_KERNEL, 0);
	dst_folio = folio_alloc(GFP_KERNEL, 0);
	KUNIT_ASSERT_NOT_NULL(test, src_folio);
	KUNIT_ASSERT_NOT_NULL(test, dst_folio);

	/* 1. Non-zero patterned shmem page */
	memcomp_fill_pattern(folio_address(src_folio), 123);
	__folio_set_locked(src_folio);
	__folio_set_swapbacked(src_folio);

	KUNIT_ASSERT_TRUE(test, memcomp_store_cache(src_folio, &token));
	KUNIT_ASSERT_NE(test, token, 0UL);
	KUNIT_ASSERT_TRUE(test, memcomp_load_folio_pin(token, &pub));
	memcomp_publish_cache_eviction(src_folio, &pub);
	memcomp_load_folio_abort(&pub);

	KUNIT_ASSERT_TRUE(test, memcomp_load_folio_pin(token, &ref));
	__folio_set_locked(dst_folio);
	__folio_set_swapbacked(dst_folio);
	memset(folio_address(dst_folio), 0xcc, PAGE_SIZE);
	ret = memcomp_load_folio(&ref, dst_folio);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, memcmp(folio_address(src_folio),
				     folio_address(dst_folio), PAGE_SIZE), 0);
	memcomp_load_folio_commit(&ref);
	KUNIT_EXPECT_FALSE(test, memcomp_entry_present(token));

	/* 2. Zero shmem page (slotless token 0) */
	{
		struct mc16_zero_owners owners;

		mc16_zero_owners_read(&owners);
		zero_before = owners.cache_pages;
		memset(folio_address(src_folio), 0, PAGE_SIZE);
		KUNIT_ASSERT_TRUE(test, memcomp_store_cache(src_folio, &token));
		KUNIT_EXPECT_EQ(test, token, 0UL);
		memcomp_publish_cache_zero();
		mc16_zero_owners_read(&owners);
		KUNIT_EXPECT_EQ(test, owners.cache_pages, zero_before + 1);

		memset(folio_address(dst_folio), 0xee, PAGE_SIZE);
		KUNIT_EXPECT_EQ(test, memcomp_load_folio_zero(dst_folio), 0);
		KUNIT_EXPECT_NULL(test, memchr_inv(folio_address(dst_folio), 0, PAGE_SIZE));
		memcomp_invalidate_cache(0);
		mc16_zero_owners_read(&owners);
		KUNIT_EXPECT_EQ(test, owners.cache_pages, zero_before);
	}

	folio_unlock(dst_folio);
	folio_put(dst_folio);
	folio_unlock(src_folio);
	folio_put(src_folio);
}

static void memcomp_kunit_rollback_and_private_id(struct kunit *test)
{
	struct memcomp_reclaim_ctx *ctx;
	struct memcomp_store_ctx store = { };
	struct memcomp_ref ref = { };
	struct folio *folio;
	unsigned long token = 0;
	unsigned short id = 0;
	int ret;

	KUNIT_ASSERT_TRUE(test, memcomp_available());

	folio = folio_alloc(GFP_KERNEL, 0);
	KUNIT_ASSERT_NOT_NULL(test, folio);
	memcomp_fill_incompressible(folio_address(folio), 0xfeedfaceULL);
	__folio_set_locked(folio);
	__folio_set_swapbacked(folio);

	/* Exercise 7.4 private_id_objcg pinning/refcounting under RCU. */
	ret = mem_cgroup_memcomp_id_get_checked(folio, &id);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, mem_cgroup_memcomp_id_get_ref(id));
	mem_cgroup_memcomp_id_put(id);
	mem_cgroup_memcomp_id_put(id);

	/* Reserve incompressible folio, fail refresh with -E2BIG, rollback cleanly. */
	ret = mc16_anon_reserve(folio, 1, NULL, &token);
	KUNIT_ASSERT_EQ(test, ret, 0);
	folio->swap = make_memcomp_entry(token);

	ctx = memcomp_reclaim_ctx_get(1, MEMCOMP_RECLAIM_DIRECT);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_TRUE(test, mc16_get(token, &ref));
	ret = mc16_anon_refresh(&ctx, folio_address(folio), 1, &store, &ref);
	if (store.staging)
		memcomp_direct_staging_put(store.staging);
	if (ctx)
		memcomp_reclaim_ctx_put(ctx);
	mc16_ref_put(&ref);
	KUNIT_EXPECT_EQ(test, ret, -E2BIG);

	memcomp_rollback_folio(folio);
	KUNIT_EXPECT_FALSE(test, memcomp_entry_present(token));
	KUNIT_EXPECT_EQ(test, folio->swap.val, 0UL);

	folio_unlock(folio);
	folio_put(folio);
}

static void memcomp_kunit_incompressible_lazyfree(struct kunit *test)
{
	struct folio *src, *dst;

	src = folio_alloc(GFP_KERNEL, 0);
	KUNIT_ASSERT_NOT_NULL(test, src);
	dst = folio_alloc(GFP_KERNEL, 0);
	KUNIT_ASSERT_NOT_NULL(test, dst);

	__folio_set_locked(src);
	__folio_set_locked(dst);
	__folio_set_swapbacked(src);
	src->mapping = (struct address_space *)FOLIO_MAPPING_ANON;

	folio_set_incompressible(src, 0x12345678U);
	KUNIT_EXPECT_TRUE(test, folio_test_incompressible(src));
	KUNIT_EXPECT_FALSE(test, folio_has_attached_private(src));
	KUNIT_EXPECT_FALSE(test, folio_needs_release(src));

	/*
	 * Simulate MADV_FREE clearing PG_swapbacked while an incompressible
	 * mark remains in folio->swap (which aliases folio->private).
	 */
	folio_clear_swapbacked(src);
	KUNIT_EXPECT_TRUE(test, folio_test_lazyfree(src));
	KUNIT_EXPECT_TRUE(test, folio_test_private(src));
	KUNIT_EXPECT_FALSE(test, folio_has_attached_private(src));
	KUNIT_EXPECT_FALSE(test, folio_needs_release(src));
	KUNIT_EXPECT_TRUE(test, filemap_release_folio(src, GFP_KERNEL));

	/* Verify migration rollback clears a copied incompressible mark. */
	__folio_set_swapbacked(src);
	KUNIT_EXPECT_EQ(test, mc16_migrate_folio(dst, src), 1);
	KUNIT_EXPECT_TRUE(test, memcomp_entry_is_mark(dst->swap));
	mc16_migrate_folio_rollback(dst, src);
	KUNIT_EXPECT_EQ(test, dst->swap.val, 0UL);

	folio_clear_incompressible(src);
	src->mapping = NULL;
	folio_unlock(dst);
	folio_put(dst);
	folio_unlock(src);
	folio_put(src);
}

static struct kunit_case memcomp_kunit_cases[] = {
	KUNIT_CASE(memcomp_kunit_format_softleaf),
	KUNIT_CASE(memcomp_kunit_codec_zsmalloc_roundtrip),
	KUNIT_CASE(memcomp_kunit_anon_lifecycle),
	KUNIT_CASE(memcomp_kunit_shmem_cache_lifecycle),
	KUNIT_CASE(memcomp_kunit_rollback_and_private_id),
	KUNIT_CASE(memcomp_kunit_incompressible_lazyfree),
	{}
};

static struct kunit_suite memcomp_kunit_suite = {
	.name = "memcomp",
	.test_cases = memcomp_kunit_cases,
};
kunit_test_suite(memcomp_kunit_suite);

#endif /* _MM_MEMCOMP_KUNIT_TEST_H */
