// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cstdio>
#include <string_view>

#include "test_framework.hpp"

int main(int argc, char** argv) {
    using namespace pmvision::test;
    const std::string_view filter = argc > 1 ? std::string_view{argv[1]} : std::string_view{};
    const Registry& reg = Registry::instance();

    std::size_t run = 0;
    std::size_t failedTests = 0;
    const auto start = std::chrono::steady_clock::now();
    for (std::size_t i = 0; i < reg.count(); ++i) {
        const TestCase& tc = reg.at(i);
        if (!filter.empty() && tc.suite.find(filter) == std::string_view::npos &&
            tc.name.find(filter) == std::string_view::npos) {
            continue;
        }
        const std::size_t before = context().failures;
        std::printf("[ RUN  ] %.*s.%.*s\n", static_cast<int>(tc.suite.size()), tc.suite.data(),
                    static_cast<int>(tc.name.size()), tc.name.data());
        tc.fn();
        ++run;
        const bool ok = context().failures == before;
        if (!ok) {
            ++failedTests;
        }
        std::printf("[ %s ] %.*s.%.*s\n", ok ? " OK " : "FAIL", static_cast<int>(tc.suite.size()), tc.suite.data(),
                    static_cast<int>(tc.name.size()), tc.name.data());
    }
    const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    std::printf("\n%zu tests, %zu checks, %zu failed tests (%.1f ms)\n", run, context().checks, failedTests, ms);
    return (failedTests == 0 && run > 0) ? 0 : 1;
}
