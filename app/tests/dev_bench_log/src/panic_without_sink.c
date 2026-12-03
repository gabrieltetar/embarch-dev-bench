#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/ztest.h>

#include "panic_common.h"

LOG_MODULE_REGISTER(dbm_panic_test, LOG_LEVEL_INF);

ZTEST_SUITE(dev_bench_log_panic_without_sink, NULL, NULL, NULL, NULL, NULL);

ZTEST(dev_bench_log_panic_without_sink, test_a_line_after_log_panic_with_no_sink_is_not_held_and_a_later_sink_never_gets_it)
{
	while (log_process()) {
	}

	log_panic();
	LOG_ERR("nobody is listening");
	while (log_process()) {
	}

	dev_bench_log_set_sink(capture_sink);

	zassert_equal(captured_len, 0, "a panic-time line must not be held; got %u lines",
		      captured_len);
	zassert_equal(dev_bench_log_backlog_dropped(), 0, "nothing was held, so nothing dropped");
}
