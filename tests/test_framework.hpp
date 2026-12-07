// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Minimal zero-dependency unit test framework.
//   QRV_TEST(suite, name) { QRV_CHECK(cond); QRV_CHECK_EQ(a, b); QRV_CHECK_NEAR(a, b, eps); }
// Registration uses static objects; the runner (test_main.cpp) supports
// filtering by substring:  pmvision_tests [filter]

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string_view>

namespace pmvision::test {

using TestFn = void (*)();

struct TestCase {
    std::string_view suite;
    std::string_view name;
    TestFn fn = nullptr;
};

/// Fixed-capacity registry (no heap use in the framework itself).
class Registry {
public:
    static constexpr std::size_t kMaxTests = 512;

    static Registry& instance() noexcept {
        static Registry r;
        return r;
    }
    bool add(std::string_view suite, std::string_view name, TestFn fn) noexcept {
        if (count_ == kMaxTests) {
            std::fprintf(stderr, "test registry full\n");
            return false;
        }
        tests_[count_++] = TestCase{suite, name, fn};
        return true;
    }
    [[nodiscard]] std::size_t count() const noexcept { return count_; }
    [[nodiscard]] const TestCase& at(std::size_t i) const noexcept { return tests_[i]; }

private:
    TestCase tests_[kMaxTests]{};
    std::size_t count_ = 0;
};

struct Context {
    std::size_t failures = 0;
    std::size_t checks = 0;
};

inline Context& context() noexcept {
    static Context c;
    return c;
}

inline void reportFailure(const char* file, int line, const char* expr) noexcept {
    ++context().failures;
    std::fprintf(stderr, "    FAIL %s:%d: %s\n", file, line, expr);
}

struct Registrar {
    Registrar(std::string_view suite, std::string_view name, TestFn fn) noexcept {
        Registry::instance().add(suite, name, fn);
    }
};

} // namespace pmvision::test

#define QRV_CONCAT_INNER(a, b) a##b
#define QRV_CONCAT(a, b) QRV_CONCAT_INNER(a, b)

#define QRV_TEST(suite, name)                                                                   \
    static void QRV_CONCAT(qrv_test_fn_, QRV_CONCAT(suite, QRV_CONCAT(_, name)))();             \
    static const ::pmvision::test::Registrar QRV_CONCAT(qrv_test_reg_,                          \
                                                        QRV_CONCAT(suite, QRV_CONCAT(_, name))){ \
        #suite, #name, &QRV_CONCAT(qrv_test_fn_, QRV_CONCAT(suite, QRV_CONCAT(_, name)))};      \
    static void QRV_CONCAT(qrv_test_fn_, QRV_CONCAT(suite, QRV_CONCAT(_, name)))()

#define QRV_CHECK(cond)                                                    \
    do {                                                                   \
        ++::pmvision::test::context().checks;                              \
        if (!(cond)) {                                                     \
            ::pmvision::test::reportFailure(__FILE__, __LINE__, #cond);    \
        }                                                                  \
    } while (false)

#define QRV_REQUIRE(cond)                                                  \
    do {                                                                   \
        ++::pmvision::test::context().checks;                              \
        if (!(cond)) {                                                     \
            ::pmvision::test::reportFailure(__FILE__, __LINE__, #cond);    \
            return;                                                        \
        }                                                                  \
    } while (false)

#define QRV_CHECK_EQ(a, b) QRV_CHECK((a) == (b))

#define QRV_CHECK_NEAR(a, b, eps)                                                          \
    QRV_CHECK(std::abs(static_cast<double>(a) - static_cast<double>(b)) <= static_cast<double>(eps))
