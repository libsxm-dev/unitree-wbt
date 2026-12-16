#pragma once
// 极简单元测试工具：避免引入第三方测试框架。
//
// 用法：
//   WBC_TEST(名称) { WBC_CHECK(条件); WBC_CHECK_NEAR(a, b, 1e-6); }
//   WBC_TEST_MAIN()
//
// 每个模块的测试可执行文件在末尾写一行 WBC_TEST_MAIN() 即可。

#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <string>
#include <vector>

namespace wbc::test {

struct TestCase {
  const char* name;
  std::function<void()> body;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> cases;
  return cases;
}

inline int& failureCount() {
  static int failures = 0;
  return failures;
}

struct Registrar {
  Registrar(const char* name, std::function<void()> body) {
    registry().push_back({name, std::move(body)});
  }
};

inline void reportFailure(const char* file, int line, const std::string& message) {
  ++failureCount();
  std::printf("  [FAIL] %s:%d: %s\n", file, line, message.c_str());
}

inline int runAll(const char* suite) {
  std::printf("== 运行测试集: %s ==\n", suite);
  int failed_cases = 0;
  for (const TestCase& test : registry()) {
    const int before = failureCount();
    try {
      test.body();
    } catch (const std::exception& e) {
      reportFailure(test.name, 0, std::string("未捕获异常: ") + e.what());
    }
    const bool ok = failureCount() == before;
    std::printf("[%s] %s\n", ok ? " OK " : "FAIL", test.name);
    if (!ok) {
      ++failed_cases;
    }
  }
  std::printf("== %s: %zu 个用例, %d 个失败 ==\n", suite, registry().size(), failed_cases);
  return failed_cases == 0 ? 0 : 1;
}

}  // namespace wbc::test

#define WBC_TEST(name)                                                   \
  static void name();                                                    \
  static ::wbc::test::Registrar wbc_test_registrar_##name(#name, name);  \
  static void name()

#define WBC_CHECK(cond)                                                        \
  do {                                                                         \
    if (!(cond)) {                                                             \
      ::wbc::test::reportFailure(__FILE__, __LINE__, "断言失败: " #cond);       \
    }                                                                          \
  } while (0)

#define WBC_CHECK_NEAR(actual, expected, tol)                                           \
  do {                                                                                  \
    const double wbc_actual = static_cast<double>(actual);                              \
    const double wbc_expected = static_cast<double>(expected);                          \
    if (!(std::fabs(wbc_actual - wbc_expected) <= (tol))) {                             \
      ::wbc::test::reportFailure(__FILE__, __LINE__,                                    \
                                 std::string("数值不相等: " #actual " = ") +            \
                                     std::to_string(wbc_actual) + ", 期望 " +           \
                                     std::to_string(wbc_expected));                     \
    }                                                                                   \
  } while (0)

#define WBC_TEST_MAIN(suite) \
  int main() { return ::wbc::test::runAll(suite); }
