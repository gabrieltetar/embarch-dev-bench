cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(embarch_dev_bench_log_test)

# crate_limits.h, which the app headers under test include (decision 56).
include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/crate_limits.cmake)

# dev_bench_log.c is linkable in isolation on purpose (see dev_bench_log.h):
# it depends on the Zephyr log subsystem and on serial_protocol.h's
# DBM_MAX_LOG_LINE_LEN, never on main.c or the UART, so a test can install a
# capturing sink where main.c installs the real one.
if(DEFINED PANIC_CASE)
  set(LOG_TEST_SOURCE src/panic_${PANIC_CASE}.c)
else()
  set(LOG_TEST_SOURCE src/main.c)
endif()

target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../src)
target_sources(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../../src/dev_bench_log.c
  ${LOG_TEST_SOURCE}
  # Registers a log module under the app's own name, so the app-module floor
  # (design.md §3 decision 39) is tested against a real match.
  src/app_module.c
)
