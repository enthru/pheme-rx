#pragma once
// CPU load per core, from FreeRTOS idle hooks: the hooks keep the idle task
// spinning (no WAITI) and add up the cycles spent between consecutive idle-loop
// passes. Load = 1 - idle cycles / elapsed cycles, updated once a second.
namespace cpuload {
void begin();
void update();          // call often; recomputes once a second
float load(int core);   // 0..1
}
