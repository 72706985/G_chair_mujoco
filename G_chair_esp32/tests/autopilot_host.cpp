// 主机端验证 autopilot.h 的 C++ 数值输出；从 stdin 读 ax az ay ry，stdout 输出 6缸mm。
#include "autopilot.h"
#include <cstdio>

int main() {
    float ax, az, ay, ry;
    while (scanf("%f %f %f %f", &ax, &az, &ay, &ry) == 4) {
        float disp[6];
        AutoPilot::update(ax, az, ay, ry, 0.02f, disp);
        printf("%.6f %.6f %.6f %.6f %.6f %.6f\n",
               disp[0], disp[1], disp[2], disp[3], disp[4], disp[5]);
    }
    return 0;
}
