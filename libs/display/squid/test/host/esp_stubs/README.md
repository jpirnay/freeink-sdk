Just enough of ESP-IDF and FreeRTOS to build the display object, the power chip
driver and the example board on the host, for `test_tps65185_power.c` (upstream only) and `display_test.c`.
Time is simulated (`simulated_time.h`): delays advance `stub_time_us` and run
the timers that come due.
