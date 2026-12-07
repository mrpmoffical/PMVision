// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <cstdint>

#include "pmvision/core/arena_allocator.hpp"

#include "test_framework.hpp"

using namespace pmvision;

QRV_TEST(Arena, AlignmentAndCapacity) {
    ArenaAllocator arena(1000);
    QRV_CHECK_EQ(arena.capacity(), 1024U);
    void* a = arena.allocateBytes(3, 1);
    void* b = arena.allocateBytes(8, 64);
    QRV_REQUIRE(a != nullptr && b != nullptr);
    QRV_CHECK_EQ(reinterpret_cast<std::uintptr_t>(b) % 64U, 0U);
    QRV_CHECK(arena.owns(a));
    QRV_CHECK(arena.owns(b));
    QRV_CHECK_EQ(arena.used(), 72U);
    QRV_CHECK(arena.allocateBytes(4096) == nullptr);
    QRV_CHECK_EQ(arena.failedAllocations(), 1U);
    QRV_CHECK(arena.allocateBytes(8, 3) == nullptr); // non power of two
}

QRV_TEST(Arena, MarkerRewindAndScopes) {
    ArenaAllocator arena(4096);
    (void)arena.allocate<std::uint32_t>(10);
    const auto m = arena.mark();
    {
        const ScopedArenaRewind scope(arena);
        (void)arena.allocate<double>(100);
        QRV_CHECK(arena.used() > m);
    }
    QRV_CHECK_EQ(arena.used(), m);
    arena.reset();
    QRV_CHECK_EQ(arena.used(), 0U);
    QRV_CHECK(arena.highWaterMark() >= 800U);
}

QRV_TEST(Arena, ImageRowsAreCacheAligned) {
    ArenaAllocator arena(1 << 16);
    const MutableGrayView img = arena.allocateImage<std::uint8_t>(100, 20);
    QRV_REQUIRE(!img.empty());
    QRV_CHECK_EQ(img.stride(), 128);
    for (std::int32_t y = 0; y < img.height(); ++y) {
        QRV_CHECK_EQ(reinterpret_cast<std::uintptr_t>(img.row(y).data()) % kCacheLineSize, 0U);
    }
    const auto integral = arena.allocateImage<std::uint32_t>(101, 21);
    QRV_CHECK_EQ(integral.stride(), 112); // 101 -> multiple of 16 elements
}

QRV_TEST(Arena, ConstructedAndOverflowSafe) {
    struct P {
        float x = 1.5F;
        int n = 3;
    };
    ArenaAllocator arena(1024);
    const auto ps = arena.allocateConstructed<P>(4);
    QRV_REQUIRE(ps.size() == 4U);
    QRV_CHECK_NEAR(ps[3].x, 1.5, 0.0);
    QRV_CHECK_EQ(ps[2].n, 3);
    QRV_CHECK(arena.allocate<std::uint64_t>(static_cast<std::size_t>(-1) / 4).empty());
}

QRV_TEST(Arena, MoveTransfersOwnership) {
    ArenaAllocator a(256);
    void* p = a.allocateBytes(16);
    ArenaAllocator b(std::move(a));
    QRV_CHECK(b.owns(p));
    QRV_CHECK_EQ(b.used(), 16U);
}

QRV_TEST(SlabPool, SlabsAreDisjointAndAligned) {
    SlabPool pool(100, 4);
    QRV_CHECK_EQ(pool.slabCount(), 4U);
    QRV_CHECK_EQ(pool.slabBytes(), 128U);
    for (std::size_t i = 0; i < 4; ++i) {
        const auto s = pool.slab(i);
        QRV_CHECK_EQ(reinterpret_cast<std::uintptr_t>(s.data()) % kCacheLineSize, 0U);
        if (i > 0) {
            QRV_CHECK(s.data() == pool.slab(i - 1).data() + 128);
        }
    }
    QRV_CHECK(pool.slab(4).empty());
}
