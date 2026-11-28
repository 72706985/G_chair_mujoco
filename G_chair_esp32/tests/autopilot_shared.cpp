// 主机端共享库封装，供 virtual_esp32.py 用 ctypes 调用真实 C++ 算法
#include "autopilot.h"

extern "C" {
void ap_update(float ax, float az, float ay, float ry, float dt, float *out) {
    AutoPilot::update(ax, az, ay, ry, dt, out);
}
void ap_reset() { AutoPilot::reset(); }
}
