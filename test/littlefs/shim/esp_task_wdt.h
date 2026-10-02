// Host stand-in: the harness has no task watchdog. It counts the feeds so a
// test can see that a long operation feeds it.
#pragma once
void esp_task_wdt_reset();
