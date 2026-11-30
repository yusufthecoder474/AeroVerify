/* test_runner.c
 *
 * The single entry point for the Unity test executable.
 *
 * How it works:
 *   - Unity needs exactly one setUp() and one tearDown()
 *     in the executable. They live here, and only here,
 *     so the two test files must not define them.
 *   - Each test file owns its tests and one run function
 *     (test_altitude_hold_run_tests() /
 *     test_protocol_run_tests()) that calls RUN_TEST()
 *     for each of its tests, in file order.
 *   - main() calls UNITY_BEGIN(), then both run functions,
 *     then returns UNITY_END(), which prints the Unity
 *     summary and returns the failure count as the exit
 *     code (0 when every test passes).
 *   - setUp() / tearDown() are empty on purpose: every
 *     test creates its own local state, so there is no
 *     shared state to set up or tear down between tests.
 */

#include "unity.h"

void test_altitude_hold_run_tests(void);
void test_protocol_run_tests(void);

void setUp(void)
{
    /* No shared state: each test builds its own local state. */
}

void tearDown(void)
{
    /* Nothing to clean up: no allocations, no globals. */
}

int main(void)
{
    UNITY_BEGIN();
    test_altitude_hold_run_tests();
    test_protocol_run_tests();
    return UNITY_END();
}
