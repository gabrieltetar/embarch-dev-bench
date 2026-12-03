#ifndef PANIC_COMMON_H
#define PANIC_COMMON_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "dev_bench_log.h"
#include "serial_protocol.h"

#define CAPTURE_DEPTH 32

static char captured[CAPTURE_DEPTH][DBM_MAX_LOG_LINE_LEN + 1];
static uint32_t captured_len;
static bool captured_panic[CAPTURE_DEPTH];

static void capture_sink(const char *line, bool panic)
{
	if (captured_len >= CAPTURE_DEPTH) {
		return;
	}
	strcpy(captured[captured_len], line);
	captured_panic[captured_len] = panic;
	captured_len++;
}

#endif
