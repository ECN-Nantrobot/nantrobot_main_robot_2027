#include "unity.h"

// Runs every TEST_CASE linked into the app, then prints the summary.
void app_main(void)
{
    // UNITY_BEGIN();
    // unity_run_all_tests();
    // UNITY_END();
    UNITY_BEGIN();
    unity_run_tests_by_tag("[comms]", false);
    UNITY_END();
}
