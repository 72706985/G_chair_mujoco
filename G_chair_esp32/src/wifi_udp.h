#pragma once
// WiFi UDP：命令/状态口 4125，GTA5 遥测口 4124（自主模式）
#ifdef USE_WIFI

#include <WiFi.h>
#include <WiFiUdp.h>
#include "wifi_config.h"
#include "config.h"
#include "autopilot.h"

extern void parse_byte(uint8_t b);
extern void handle_text_cmd(const String &c);
extern bool wifi_autopilot_is_on();
extern void wifi_autopilot_tick(float ax, float az, float ay, float ry, float dt);

#ifndef TELEMETRY_UDP_PORT
#define TELEMETRY_UDP_PORT 4124
#endif

static WiFiUDP wifiUdp;             // 命令 + 状态回传
static WiFiUDP teleUdp;             // GTA5 遥测接收
static IPAddress hostIP;
static bool haveHost = false;
static float tele_ax = 0, tele_az = 0, tele_ay = 0, tele_ry = 0;
static unsigned long last_tele_ms = 0, last_ap_tick_ms = 0;

void wifi_setup() {
    WiFi.mode(WIFI_STA);
    Serial.printf("[wifi] 扫描AP... ");
    int n = WiFi.scanNetworks();
    Serial.printf("%d 个\n", n);
    for (int i = 0; i < n && i < 12; i++)
        Serial.printf("[wifi]   %d: %s (ch%d, %ddBm)\n",
                      i, WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("[wifi] 连接 ");
    Serial.println(WIFI_SSID);
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_CONNECT_TIMEOUT) {
        delay(300);
        Serial.print('.');
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("\n[wifi] IP=");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("\n[wifi] 连接失败，检查 wifi_config.h");
    }
    wifiUdp.begin(WIFI_UDP_PORT);
    teleUdp.begin(TELEMETRY_UDP_PORT);
    Serial.printf("[wifi] 命令/状态 UDP %d, 遥测 UDP %d\n",
                  WIFI_UDP_PORT, TELEMETRY_UDP_PORT);
}

void wifi_loop() {
    // --- 命令口：'#' 开头按文本命令，否则二进制 6轴帧 ---
    int n = wifiUdp.parsePacket();
    if (n > 0) {
        hostIP = wifiUdp.remoteIP();
        haveHost = true;
        uint8_t buf[128];
        int len = wifiUdp.read(buf, min(n, (int)sizeof(buf)));
        if (len > 0 && buf[0] == '#') {
            String cmd;
            for (int i = 0; i < len; i++) {
                if (buf[i] == '\n' || buf[i] == '\r') break;
                cmd += (char)buf[i];
            }
            handle_text_cmd(cmd);
        } else {
            for (int i = 0; i < len; i++) parse_byte(buf[i]);
        }
    }

    // --- 遥测口：GTA5 25 个空格分隔浮点数 ---
    int tn = teleUdp.parsePacket();
    if (tn > 0) {
        char tbuf[256];
        int len = teleUdp.read(tbuf, min(tn, (int)sizeof(tbuf) - 1));
        tbuf[len] = 0;
        float ax, az, ay, ry;
        if (AutoPilot::parse_telemetry(tbuf, ax, az, ay, ry)) {
            tele_ax = ax; tele_az = az; tele_ay = ay; tele_ry = ry;
            last_tele_ms = millis();
        }
    }

    // 自主模式 50Hz 推进；断流 >500ms 则保持当前位置
    if (wifi_autopilot_is_on() && millis() - last_tele_ms < 500
            && millis() - last_ap_tick_ms >= 20) {
        last_ap_tick_ms = millis();
        wifi_autopilot_tick(tele_ax, tele_az, tele_ay, tele_ry, 0.02f);
    }
}

void wifi_send_status(const char *frame, int len) {
    if (len <= 0) return;
    if (haveHost) {
        wifiUdp.beginPacket(hostIP, WIFI_UDP_PORT);
        wifiUdp.write((const uint8_t *)frame, len);
        wifiUdp.endPacket();
    }
    // 自主模式下没有控制端包，按配置固定发往监控主机
    IPAddress monitor;
    if (monitor.fromString(STATUS_IP) && monitor != IPAddress(0, 0, 0, 0)) {
        wifiUdp.beginPacket(monitor, WIFI_UDP_PORT);
        wifiUdp.write((const uint8_t *)frame, len);
        wifiUdp.endPacket();
    }
}

#endif  // USE_WIFI
