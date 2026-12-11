#pragma once
// Minimal Unity-compatible shim for the host CMake runner (host_test/CMakeLists.txt).
// It implements only the subset of the Unity API that firmware/test uses, with the same argument order as Unity,
// so the same test files build unchanged under `pio test -e native`, which uses the real Unity.
// Real Unity casts the arguments of every integer assertion (TEST_ASSERT_EQUAL*, TEST_ASSERT_GREATER_THAN, ...) to an
// integer, so 0.4f silently becomes 0. The shim refuses a floating-point argument there at compile time; float
// comparisons must use the _FLOAT forms, which Unity 2.6 provides.
#include <csetjmp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <type_traits>

namespace unity_shim {
struct State {
    int tests = 0, failures = 0, ignored = 0;
    const char* current = "";
    bool failed = false;
    std::jmp_buf abort_frame;
};
inline State& state() { static State s; return s; }
[[noreturn]] inline void fail(const char* file, int line, const char* msg) {
    std::printf("%s:%d:%s:FAIL: %s\n", file, line, state().current, msg);
    state().failed = true;
    std::longjmp(state().abort_frame, 1);
}
inline void failInt(const char* file, int line, long long e, long long a, const char* what) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "%sExpected %lld Was %lld", what, e, a);
    fail(file, line, buf);
}
inline void failUint(const char* file, int line, unsigned long long e, unsigned long long a, const char* what) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "%sExpected 0x%llX (%llu) Was 0x%llX (%llu)", what, e, e, a, a);
    fail(file, line, buf);
}
inline void failFloat(const char* file, int line, double d, double e, double a) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "Expected %.6g Was %.6g (delta %.6g)", e, a, d);
    fail(file, line, buf);
}
inline void run(void (*fn)(), const char* name, int line, void (*setup)(), void (*teardown)()) {
    State& s = state();
    s.current = name;
    s.failed = false;
    ++s.tests;
    if (setjmp(s.abort_frame) == 0) {
        setup();
        fn();
    }
    if (setjmp(s.abort_frame) == 0) teardown();
    if (s.failed) ++s.failures;
    else std::printf("%s:%d:%s:PASS\n", __FILE__, line, name);
}
inline int end() {
    State& s = state();
    std::printf("\n-----------------------\n%d Tests %d Failures %d Ignored\n%s\n", s.tests, s.failures, s.ignored,
                s.failures ? "FAIL" : "OK");
    return s.failures;
}
}  // namespace unity_shim

void setUp(void);
void tearDown(void);

#define UNITY_BEGIN() (unity_shim::state() = unity_shim::State{}, 0)
#define UNITY_END() unity_shim::end()
#define RUN_TEST(fn) unity_shim::run(fn, #fn, __LINE__, setUp, tearDown)

#define TEST_FAIL_MESSAGE(msg) unity_shim::fail(__FILE__, __LINE__, msg)
#define TEST_FAIL() unity_shim::fail(__FILE__, __LINE__, "")
#define TEST_MESSAGE(msg) std::printf("%s:%d:INFO: %s\n", __FILE__, __LINE__, msg)
#define TEST_ASSERT_MESSAGE(c, msg) do { if (!(c)) unity_shim::fail(__FILE__, __LINE__, msg); } while (0)
#define TEST_ASSERT(c) TEST_ASSERT_MESSAGE(c, "Expression Evaluated To FALSE: " #c)
#define TEST_ASSERT_TRUE(c) TEST_ASSERT_MESSAGE((c), "Expected TRUE Was FALSE: " #c)
#define TEST_ASSERT_FALSE(c) TEST_ASSERT_MESSAGE(!(c), "Expected FALSE Was TRUE: " #c)
#define TEST_ASSERT_TRUE_MESSAGE(c, msg) TEST_ASSERT_MESSAGE((c), msg)
#define TEST_ASSERT_FALSE_MESSAGE(c, msg) TEST_ASSERT_MESSAGE(!(c), msg)
#define TEST_ASSERT_NULL(p) TEST_ASSERT_MESSAGE((p) == nullptr, "Expected NULL")
#define TEST_ASSERT_NOT_NULL(p) TEST_ASSERT_MESSAGE((p) != nullptr, "Expected Non-NULL")

#define UNITY_SHIM_NOT_FLOAT(x) static_assert(!std::is_floating_point<std::decay_t<decltype(x)>>::value, \
    "integer Unity assertion given a floating-point value; real Unity casts it to an integer: use the _FLOAT form")
#define UNITY_SHIM_INTS(e, a) UNITY_SHIM_NOT_FLOAT(e); UNITY_SHIM_NOT_FLOAT(a)

#define UNITY_SHIM_EQ_INT(e, a, T, what) do { UNITY_SHIM_INTS(e, a); const long long e_ = (long long)(T)(e); const long long a_ = (long long)(T)(a); \
    if (e_ != a_) unity_shim::failInt(__FILE__, __LINE__, e_, a_, what); } while (0)
#define UNITY_SHIM_EQ_UINT(e, a, T, what) do { UNITY_SHIM_INTS(e, a); const unsigned long long e_ = (unsigned long long)(T)(e); \
    const unsigned long long a_ = (unsigned long long)(T)(a); \
    if (e_ != a_) unity_shim::failUint(__FILE__, __LINE__, e_, a_, what); } while (0)

#define TEST_ASSERT_EQUAL(e, a) UNITY_SHIM_EQ_INT(e, a, long long, "")
#define TEST_ASSERT_EQUAL_INT(e, a) UNITY_SHIM_EQ_INT(e, a, long long, "")
#define TEST_ASSERT_EQUAL_INT8(e, a) UNITY_SHIM_EQ_INT(e, a, int8_t, "")
#define TEST_ASSERT_EQUAL_INT16(e, a) UNITY_SHIM_EQ_INT(e, a, int16_t, "")
#define TEST_ASSERT_EQUAL_INT32(e, a) UNITY_SHIM_EQ_INT(e, a, int32_t, "")
#define TEST_ASSERT_EQUAL_UINT(e, a) UNITY_SHIM_EQ_UINT(e, a, unsigned long long, "")
#define TEST_ASSERT_EQUAL_UINT8(e, a) UNITY_SHIM_EQ_UINT(e, a, uint8_t, "")
#define TEST_ASSERT_EQUAL_UINT16(e, a) UNITY_SHIM_EQ_UINT(e, a, uint16_t, "")
#define TEST_ASSERT_EQUAL_UINT32(e, a) UNITY_SHIM_EQ_UINT(e, a, uint32_t, "")
#define TEST_ASSERT_EQUAL_HEX8(e, a) UNITY_SHIM_EQ_UINT(e, a, uint8_t, "")
#define TEST_ASSERT_EQUAL_HEX16(e, a) UNITY_SHIM_EQ_UINT(e, a, uint16_t, "")
#define TEST_ASSERT_EQUAL_HEX32(e, a) UNITY_SHIM_EQ_UINT(e, a, uint32_t, "")
#define TEST_ASSERT_EQUAL_MESSAGE(e, a, msg) do { UNITY_SHIM_INTS(e, a); if ((long long)(e) != (long long)(a)) \
    unity_shim::failInt(__FILE__, __LINE__, (long long)(e), (long long)(a), msg ": "); } while (0)
#define TEST_ASSERT_EQUAL_INT_MESSAGE(e, a, msg) TEST_ASSERT_EQUAL_MESSAGE(e, a, msg)
#define TEST_ASSERT_EQUAL_UINT8_MESSAGE(e, a, msg) TEST_ASSERT_EQUAL_MESSAGE((uint8_t)(e), (uint8_t)(a), msg)
#define TEST_ASSERT_EQUAL_UINT16_MESSAGE(e, a, msg) TEST_ASSERT_EQUAL_MESSAGE((uint16_t)(e), (uint16_t)(a), msg)
#define TEST_ASSERT_EQUAL_HEX16_MESSAGE(e, a, msg) TEST_ASSERT_EQUAL_MESSAGE((uint16_t)(e), (uint16_t)(a), msg)

#define TEST_ASSERT_INT_WITHIN(d, e, a) do { UNITY_SHIM_INTS(e, a); UNITY_SHIM_NOT_FLOAT(d); const long long d_ = (long long)(d), e_ = (long long)(e), a_ = (long long)(a); \
    if ((a_ > e_ ? a_ - e_ : e_ - a_) > d_) unity_shim::failInt(__FILE__, __LINE__, e_, a_, "Values Not Within Delta: "); } while (0)
#define TEST_ASSERT_UINT_WITHIN(d, e, a) TEST_ASSERT_INT_WITHIN(d, e, a)

#define UNITY_SHIM_CMP_T(thr, a, T, op, what) do { const T t_ = (T)(thr), a_ = (T)(a); \
    if (!(a_ op t_)) { char b_[160]; std::snprintf(b_, sizeof b_, "Expected %s %.6g Was %.6g", what, (double)t_, \
    (double)a_); unity_shim::fail(__FILE__, __LINE__, b_); } } while (0)
#define UNITY_SHIM_CMP(thr, a, op, what) do { UNITY_SHIM_INTS(thr, a); UNITY_SHIM_CMP_T(thr, a, long long, op, what); } while (0)
#define TEST_ASSERT_GREATER_THAN(thr, a) UNITY_SHIM_CMP(thr, a, >, "greater than")
#define TEST_ASSERT_LESS_THAN(thr, a) UNITY_SHIM_CMP(thr, a, <, "less than")
#define TEST_ASSERT_GREATER_OR_EQUAL(thr, a) UNITY_SHIM_CMP(thr, a, >=, "greater or equal to")
#define TEST_ASSERT_LESS_OR_EQUAL(thr, a) UNITY_SHIM_CMP(thr, a, <=, "less or equal to")
#define TEST_ASSERT_GREATER_THAN_FLOAT(thr, a) UNITY_SHIM_CMP_T(thr, a, float, >, "greater than")
#define TEST_ASSERT_LESS_THAN_FLOAT(thr, a) UNITY_SHIM_CMP_T(thr, a, float, <, "less than")
#define TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(thr, a) UNITY_SHIM_CMP_T(thr, a, float, >=, "greater or equal to")
#define TEST_ASSERT_LESS_OR_EQUAL_FLOAT(thr, a) UNITY_SHIM_CMP_T(thr, a, float, <=, "less or equal to")

#define TEST_ASSERT_FLOAT_WITHIN(d, e, a) do { const double d_ = (double)(d), e_ = (double)(e), a_ = (double)(a); \
    if (!(std::fabs(a_ - e_) <= d_)) unity_shim::failFloat(__FILE__, __LINE__, d_, e_, a_); } while (0)
#define TEST_ASSERT_FLOAT_WITHIN_MESSAGE(d, e, a, msg) do { const double d_ = (double)(d), e_ = (double)(e), a_ = (double)(a); \
    if (!(std::fabs(a_ - e_) <= d_)) { std::printf("%s\n", msg); unity_shim::failFloat(__FILE__, __LINE__, d_, e_, a_); } } while (0)
#define TEST_ASSERT_EQUAL_FLOAT(e, a) TEST_ASSERT_FLOAT_WITHIN(std::fabs((double)(e)) * 0.00001 + 1e-30, e, a)

#define TEST_ASSERT_EQUAL_STRING(e, a) do { if (std::strcmp((e), (a)) != 0) { char b_[200]; \
    std::snprintf(b_, sizeof b_, "Expected '%s' Was '%s'", (e), (a)); unity_shim::fail(__FILE__, __LINE__, b_); } } while (0)
#define TEST_ASSERT_EQUAL_MEMORY(e, a, n) do { const uint8_t* e_ = (const uint8_t*)(e); const uint8_t* a_ = (const uint8_t*)(a); \
    for (size_t i_ = 0; i_ < (size_t)(n); ++i_) { if (e_[i_] != a_[i_]) { char b_[160]; \
    std::snprintf(b_, sizeof b_, "Memory Mismatch. Byte %zu Expected 0x%02X Was 0x%02X", i_, e_[i_], a_[i_]); \
    unity_shim::fail(__FILE__, __LINE__, b_); } } } while (0)
#define TEST_ASSERT_EQUAL_HEX8_ARRAY(e, a, n) TEST_ASSERT_EQUAL_MEMORY(e, a, n)
#define TEST_ASSERT_EQUAL_UINT8_ARRAY(e, a, n) TEST_ASSERT_EQUAL_MEMORY(e, a, n)
#define TEST_ASSERT_EQUAL_UINT16_ARRAY(e, a, n) do { for (size_t j_ = 0; j_ < (size_t)(n); ++j_) \
    TEST_ASSERT_EQUAL_UINT16((e)[j_], (a)[j_]); } while (0)
