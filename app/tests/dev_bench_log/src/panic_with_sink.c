#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/ztest.h>

#include "panic_common.h"

LOG_MODULE_REGISTER(dbm_panic_test, LOG_LEVEL_INF);

ZTEST_SUITE(dev_bench_log_panic_with_sink, NULL, NULL, NULL, NULL, NULL);

ZTEST(dev_bench_log_panic_with_sink, test_a_line_after_log_panic_reaches_the_sink_flagged_panic_without_a_drain)
{
	dev_bench_log_set_sink(capture_sink);
	while (log_process()) {
	}
	captured_len = 0;

	log_panic();
	LOG_ERR("fatal line");

	zassert_equal(captured_len, 1, "expected one line with no drain, got %u", captured_len);
	zassert_not_null(strstr(captured[0], "fatal line"), "got '%s'", captured[0]);
	zassert_true(captured_panic[0], "the fatal-path line must carry panic == true");
}
