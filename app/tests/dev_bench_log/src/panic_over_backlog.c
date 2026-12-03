#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/ztest.h>

#include "panic_common.h"

LOG_MODULE_REGISTER(dbm_panic_test, LOG_LEVEL_INF);

ZTEST_SUITE(dev_bench_log_panic_over_backlog, NULL, NULL, NULL, NULL, NULL);

ZTEST(dev_bench_log_panic_over_backlog, test_lines_held_before_panic_stay_held_and_flush_to_a_later_sink_unflagged_then_panic_lines_are_not_held)
{
	while (log_process()) {
	}
	LOG_ERR("held before panic");
	while (log_process()) {
	}

	log_panic();
	LOG_ERR("logged after panic");
	while (log_process()) {
	}

	dev_bench_log_set_sink(capture_sink);

	zassert_equal(captured_len, 1, "expected only the pre-panic line, got %u", captured_len);
	zassert_not_null(strstr(captured[0], "held before panic"), "got '%s'", captured[0]);
	zassert_false(captured_panic[0], "a flushed backlog line is not a fatal-path line");
}
