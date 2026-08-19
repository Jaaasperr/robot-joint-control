/**
 * @file test_framework.h
 * @brief Minimal single-header assertion framework for the C unit tests.
 *
 * Deliberately tiny (no dependencies beyond libc) so the tests build with
 * any C99 compiler: gcc, clang, zig cc, MSVC.
 */
#ifndef TEST_FRAMEWORK_H
#define TEST_FRAMEWORK_H

#include <math.h>
#include <stdio.h>

static int tf_failures = 0;
static int tf_checks = 0;

#define CHECK(cond) \
    do { \
        tf_checks++; \
        if (!(cond)) { \
            tf_failures++; \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)

#define CHECK_EQ_INT(a, b) \
    do { \
        tf_checks++; \
        long tf_a = (long)(a); \
        long tf_b = (long)(b); \
        if (tf_a != tf_b) { \
            tf_failures++; \
            printf("FAIL %s:%d: %s == %s (%ld != %ld)\n", \
                   __FILE__, __LINE__, #a, #b, tf_a, tf_b); \
        } \
    } while (0)

#define CHECK_NEAR(a, b, tol) \
    do { \
        tf_checks++; \
        double tf_a = (a); \
        double tf_b = (b); \
        if (fabs(tf_a - tf_b) > (tol)) { \
            tf_failures++; \
            printf("FAIL %s:%d: |%s - %s| = %g > %g\n", \
                   __FILE__, __LINE__, #a, #b, fabs(tf_a - tf_b), (double)(tol)); \
        } \
    } while (0)

#define RUN_TEST(fn) \
    do { \
        int before = tf_failures; \
        fn(); \
        printf("%-45s %s\n", #fn, (tf_failures == before) ? "PASS" : "FAIL"); \
    } while (0)

#define TEST_SUMMARY() \
    (printf("%d checks, %d failures\n", tf_checks, tf_failures), \
     (tf_failures == 0) ? 0 : 1)

#endif /* TEST_FRAMEWORK_H */
