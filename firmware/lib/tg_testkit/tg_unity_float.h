#pragma once
// Float threshold assertions for the firmware tests.
// Unity's TEST_ASSERT_GREATER_THAN / LESS_THAN / ..._OR_EQUAL cast both values to an integer, so a float threshold
// such as 0.4f becomes 0 and the check is wrong. Float comparisons use the _FLOAT forms below. Unity 2.6 defines
// them; these fallbacks only keep an older Unity building with the same meaning (NaN fails, as in Unity).
#include <unity.h>

#ifndef TEST_ASSERT_GREATER_THAN_FLOAT
#define TEST_ASSERT_GREATER_THAN_FLOAT(threshold, actual) \
    TEST_ASSERT_TRUE_MESSAGE((float)(actual) > (float)(threshold), "Expected greater than threshold")
#endif
#ifndef TEST_ASSERT_LESS_THAN_FLOAT
#define TEST_ASSERT_LESS_THAN_FLOAT(threshold, actual) \
    TEST_ASSERT_TRUE_MESSAGE((float)(actual) < (float)(threshold), "Expected less than threshold")
#endif
#ifndef TEST_ASSERT_GREATER_OR_EQUAL_FLOAT
#define TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(threshold, actual) \
    TEST_ASSERT_TRUE_MESSAGE((float)(actual) >= (float)(threshold), "Expected greater or equal to threshold")
#endif
#ifndef TEST_ASSERT_LESS_OR_EQUAL_FLOAT
#define TEST_ASSERT_LESS_OR_EQUAL_FLOAT(threshold, actual) \
    TEST_ASSERT_TRUE_MESSAGE((float)(actual) <= (float)(threshold), "Expected less or equal to threshold")
#endif
