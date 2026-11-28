// 主机端验证 autopilot.h 的 UDP 遥测解析；stdin 每行一个报文，输出 ok ax az ay ry
#include "autopilot.h"
#include <cstdio>
int main() {
    char line[512];
    while (fgets(line, sizeof(line), stdin)) {
        float ax=0, az=0, ay=0, ry=0;
        bool ok = AutoPilot::parse_telemetry(line, ax, az, ay, ry);
        printf("%d %.4f %.4f %.4f %.4f\n", ok ? 1 : 0, ax, az, ay, ry);
    }
    return 0;
}
