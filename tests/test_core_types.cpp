// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/static_vector.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/version.hpp"

#include "test_framework.hpp"

using namespace pmvision;

QRV_TEST(Status, DefaultIsOk) {
    const Status s;
    QRV_CHECK(s.isOk());
    QRV_CHECK(static_cast<bool>(s));
    QRV_CHECK(s.message() == "Ok");
    const Status e = ErrorCode::OutOfMemory;
    QRV_CHECK(!e);
    QRV_CHECK(e.message() == "OutOfMemory");
}

QRV_TEST(Result, ValueAndError) {
    const Result<int> v = 42;
    QRV_CHECK(v.hasValue());
    QRV_CHECK_EQ(*v, 42);
    const Result<int> e = ErrorCode::NotFound;
    QRV_CHECK(!e);
    QRV_CHECK(e.error() == ErrorCode::NotFound);
    QRV_CHECK_EQ(e.valueOr(7), 7);
}

QRV_TEST(StaticVector, CapacityIsEnforced) {
    StaticVector<int, 3> v;
    QRV_CHECK(v.pushBack(1));
    QRV_CHECK(v.pushBack(2));
    QRV_CHECK(v.pushBack(3));
    QRV_CHECK(!v.pushBack(4));
    QRV_CHECK_EQ(v.size(), 3U);
    v.eraseUnordered(0);
    QRV_CHECK_EQ(v.size(), 2U);
    QRV_CHECK_EQ(v[0], 3);
    int sum = 0;
    for (int x : v) {
        sum += x;
    }
    QRV_CHECK_EQ(sum, 5);
    v.resize(10);
    QRV_CHECK_EQ(v.size(), 3U);
}

QRV_TEST(Rect, IntersectAndInflate) {
    constexpr Rect a{0, 0, 10, 10};
    constexpr Rect b{5, 5, 10, 10};
    static_assert(a.intersect(b) == Rect{5, 5, 5, 5});
    static_assert(a.intersect(Rect{20, 20, 1, 1}).empty());
    constexpr Rect bounds{0, 0, 100, 100};
    static_assert(Rect{2, 2, 4, 4}.inflated(5, bounds) == Rect{0, 0, 11, 11});
    QRV_CHECK(a.contains(Point2i{9, 9}));
    QRV_CHECK(!a.contains(Point2i{10, 9}));
}

QRV_TEST(Version, HeaderMatchesBinary) { QRV_CHECK(linkedVersion() == kVersionString); }
