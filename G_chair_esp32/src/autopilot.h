#pragma once
// autopilot.h — ESP32 自主模式：GTA5 UDP 遥测 -> 映射 -> IK -> 6缸位移(mm)
// 数值与上位机 motion_pipeline.py / params.py / motion_map.py 同源。
#include <Arduino.h>
#include <math.h>

namespace AutoPilot {

// 几何（mm），来自 G_chair_mujoco/params.py；+Y=后方
static const float BASE[6][2] = {
    {112.272313f, 528.199704f}, {-112.272313f, 528.199704f},
    {-513.570519f, -166.869177f}, {-401.298206f, -361.330527f},
    {401.298206f, -361.330527f}, {513.570519f, -166.869177f}
};
static const float PLAT[6][2] = {
    {208.397511f, 215.801940f}, {-208.397511f, 215.801940f},
    {-291.088718f, 72.576569f}, {-82.691207f, -288.378509f},
    {82.691207f, -288.378509f}, {291.088718f, 72.576569f}
};
static const float HEIGHT = 663.903294f;  // 中位平台高度
static const float LEG_MIDDLE = 740.0f;   // 中位腿长

// 增益，来自 motion_map.DEFAULT_GAINS
static const float G_ROLL = 35.0f, G_PITCH = 30.0f, G_YAW = 10.0f;
static const float G_SWAY = 100.0f, G_SURGE = -100.0f, G_HEAVE = 50.0f;

static float lp[4] = {0, 0, 0, 0};        // ax, az, ay, rot_y 低通状态
static bool lp_init = false;
static float wo_prev[6] = {0}, wo_out[6] = {0};
static bool wo_init = false;

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static void rotate(float rx, float ry, float rz,
                   float px, float py,
                   float &ox, float &oy, float &oz) {
    // R = Rz * Ry * Rx，平台铰点 z=0
    float y1 = cosf(rx) * py;             // - sin(rx)*0
    float z1 = sinf(rx) * py;             // + cos(rx)*0
    float x2 = cosf(ry) * px + sinf(ry) * z1;
    float z2 = -sinf(ry) * px + cosf(ry) * z1;
    ox = cosf(rz) * x2 - sinf(rz) * y1;
    oy = sinf(rz) * x2 + cosf(rz) * y1;
    oz = z2;
}

static void inverse_kinematics(float x, float y, float z,
                               float roll, float pitch, float yaw,
                               float disp_mm[6]) {
    for (int i = 0; i < 6; i++) {
        float px, py, pz;
        rotate(roll, pitch, yaw, PLAT[i][0], PLAT[i][1], px, py, pz);
        float wx = px + x, wy = py + y, wz = pz + z + HEIGHT;
        float dx = wx - BASE[i][0], dy = wy - BASE[i][1], dz = wz;
        disp_mm[i] = sqrtf(dx * dx + dy * dy + dz * dz) - LEG_MIDDLE;
    }
}

/// 输入车体加速度(G)与偏航角速度(rad/s)，输出 6缸位移(mm)
static void update(float ax, float az, float ay, float ry, float dt,
                   float disp_mm[6]) {
    if (!lp_init) {
        lp[0] = ax; lp[1] = az; lp[2] = ay; lp[3] = ry;
        lp_init = true;
    } else {
        float a = dt / (0.15f + dt);       // 低通 tau=0.15s，与上位机一致
        lp[0] += a * (ax - lp[0]);
        lp[1] += a * (az - lp[1]);
        lp[2] += a * (ay - lp[2]);
        lp[3] += a * (ry - lp[3]);
    }

    float raw[6];
    raw[0] = clampf(lp[0] * G_SWAY,  -50, 50);     // sway  mm
    raw[1] = clampf(lp[1] * G_SURGE, -50, 50);     // surge mm
    raw[2] = clampf(lp[2] * G_HEAVE, -30, 30);     // heave mm
    raw[3] = clampf(-lp[0] * G_ROLL, -6, 6) * (PI / 180.0f);
    raw[4] = clampf(-lp[1] * G_PITCH, -6, 6) * (PI / 180.0f);
    raw[5] = clampf(lp[3] * G_YAW, -8, 8) * (PI / 180.0f);

    // 洗出高通 tau=2.5s
    if (!wo_init) {
        for (int i = 0; i < 6; i++) { wo_prev[i] = raw[i]; wo_out[i] = 0; }
        wo_init = true;
    } else {
        float a = 2.5f / (2.5f + dt);
        for (int i = 0; i < 6; i++) {
            wo_out[i] = a * (wo_out[i] + raw[i] - wo_prev[i]);
            wo_prev[i] = raw[i];
        }
    }

    inverse_kinematics(wo_out[0], wo_out[1], wo_out[2],
                       wo_out[3], wo_out[4], wo_out[5], disp_mm);
    for (int i = 0; i < 6; i++)
        disp_mm[i] = clampf(disp_mm[i], -95.0f, 95.0f);
}

static void reset() {
    lp_init = false; wo_init = false;
    for (int i = 0; i < 6; i++) { lp[i] = 0; wo_prev[i] = 0; wo_out[i] = 0; }
}

/// 解析 "25个空格分隔浮点数"，取 ch0/1/2/6。成功返回 true
static bool parse_telemetry(const char *s, float &ax, float &az, float &ay, float &ry) {
    float vals[25]; int n = 0;
    const char *p = s;
    while (*p && n < 25) {
        while (*p == ' ' || *p == ',' || *p == '\r' || *p == '\n') p++;
        if (!*p) break;
        char *end = nullptr;
        float v = strtof(p, &end);
        if (end == p) return false;
        vals[n++] = v;
        p = end;
    }
    if (n < 25) return false;
    ax = vals[0]; az = vals[1]; ay = vals[2]; ry = vals[6];
    return isfinite(ax) && isfinite(az) && isfinite(ay) && isfinite(ry);
}

}  // namespace AutoPilot
