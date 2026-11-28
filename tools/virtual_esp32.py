#!/usr/bin/env python3
"""virtual_esp32.py — 主机上模拟 ESP32 自主 WiFi 模式，用于无硬件联调。

用编译后的 C++ autopilot.h（ctypes）算映射/IK，模拟：
  UDP 4124 收 GTA5 遥测 → 6缸步数 → $ 状态帧发到监控主机 :4125
  UDP 4125 收文本命令 #A/#B/#N/#V，回 OK 文本

默认 --seconds 不限；Ctrl+C 退出。
"""
import argparse
import ctypes
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
FW = os.path.join(ROOT, 'G_chair_esp32')
DIV = 65535 / 38400
CENTER = 19200


def build_lib():
    compiler = shutil.which('g++')
    if not compiler:
        raise RuntimeError('未安装 g++')
    td = tempfile.mkdtemp(prefix='gchair_ap_')
    lib = os.path.join(td, 'libautopilot.so')
    r = subprocess.run([
        compiler, '-O2', '-shared', '-fPIC',
        '-I' + os.path.join(FW, 'tests', 'host_stub'),
        '-I' + os.path.join(FW, 'src'),
        os.path.join(FW, 'tests', 'autopilot_shared.cpp'), '-o', lib],
        capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(r.stderr[:300])
    ap = ctypes.CDLL(lib)
    ap.ap_update.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_float,
                             ctypes.c_float, ctypes.c_float,
                             ctypes.POINTER(ctypes.c_float)]
    ap.ap_reset.restype = None
    return ap, td


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tele-port', type=int, default=4124)
    ap.add_argument('--cmd-port', type=int, default=4125)
    ap.add_argument('--status-ip', default='127.0.0.1')
    ap.add_argument('--status-port', type=int, default=0,
                    help='状态帧目标端口，默认同--cmd-port')
    ap.add_argument('--seconds', type=float, default=0)
    ap.add_argument('--verbose', action='store_true')
    a = ap.parse_args()

    lib, td = build_lib()
    tele = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tele.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    tele.bind(('0.0.0.0', a.tele_port))
    tele.settimeout(0.005)
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    cmd.bind(('0.0.0.0', a.cmd_port))
    cmd.settimeout(0.005)

    last_steps = [CENTER] * 6
    on = False
    last_tele = 0.0
    last_tick = 0.0
    last_ax = last_az = last_ay = last_ry = 0.0
    out = (ctypes.c_float * 6)()
    print('虚拟ESP32: 遥测:%d 命令/状态:%d -> %s' %
          (a.tele_port, a.cmd_port, a.status_ip), flush=True)
    t0 = time.time()
    try:
        while True:
            if a.seconds and time.time() - t0 > a.seconds:
                break
            try:
                for _ in range(8):   # 限制每轮收包数，避免命令通道被饿死
                    data, addr = tele.recvfrom(2048)
                    parts = data.decode('ascii', 'ignore').replace(',', ' ').split()
                    if len(parts) >= 25:
                        v = [float(x) for x in parts[:25]]
                        if all(abs(x) < 1000 for x in v[:7]):
                            last_ax, last_az, last_ay, last_ry = v[0], v[1], v[2], v[6]
                            last_tele = time.time()
            except socket.timeout:
                pass
            try:
                for _ in range(8):
                    data, addr = cmd.recvfrom(1024)
                    text = data.decode('ascii', 'ignore').strip()
                    if text.startswith('#'):
                        print('[cmd]', text, flush=True)
                        if text == '#A':
                            on = True; lib.ap_reset()
                            cmd.sendto(b'OK autopilot ON\n', addr)
                        elif text == '#B':
                            on = False
                            cmd.sendto(b'OK HOLD\n', addr)
                        elif text == '#N':
                            on = False   # 回中先停自主，否则下一帧又覆盖
                            last_steps = [CENTER] * 6
                            cmd.sendto(b'OK neutral\n', addr)
                        elif text == '#V':
                            cmd.sendto(('FW virtual divisor=%.9f\n' % DIV).encode(), addr)
            except socket.timeout:
                pass

            if on and time.time() - last_tele < 0.5 and time.time() - last_tick >= 0.02:
                last_tick = time.time()
                lib.ap_update(last_ax, last_az, last_ay, last_ry, 0.02, out)
                for i in range(6):
                    target = CENTER + int(round(out[i] / 0.005))
                    delta = max(-440, min(440, target - last_steps[i]))
                    last_steps[i] += delta
            cur = last_steps
            if a.verbose and int(time.time() * 10) % 20 == 0:
                print('[state] on=%d cur0=%d' % (1 if on else 0, cur[0]), flush=True)
            body = ','.join(str(x) for x in cur + cur) + ',0,1,0,A%d,L0' % (1 if on else 0)
            cmd.sendto(('$' + body + '\n').encode(),
                       (a.status_ip, a.status_port or a.cmd_port))
            time.sleep(0.02)
    finally:
        tele.close(); cmd.close()
        shutil.rmtree(td, ignore_errors=True)
        print('虚拟ESP32已退出')


if __name__ == '__main__':
    main()
