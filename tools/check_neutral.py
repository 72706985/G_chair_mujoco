#!/usr/bin/env python3
"""check_neutral.py — 诊断 ESP32 六缸"回中歪"问题。

默认只离线打印期望值；加 --serial 才发帧到硬件并按 $ 状态帧回报实测步数。

用法:
  ./.venv/bin/python tools/check_neutral.py                       # 只读
  sudo ./.venv/bin/python tools/check_neutral.py --serial /dev/ttyUSB0
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
sys.path.insert(0, ROOT)
from host_app import build_frame, load_zero

NAMES = ['右后(cyl0)', '左后(cyl1)', '左中(cyl2)',
         '左前(cyl3)', '右前(cyl4)', '右中(cyl5)']
DIV = 65535 / 38400
CENTER = 19200


def expected_steps(zero_mm):
    v = build_frame(zero_mm)  # 与实机完全相同的帧生成路径
    return [int(round(((v[2 + 2 * k] << 8) | v[3 + 2 * k]) / DIV))
            for k in range(6)]


def read_status(s, seconds=1.0):
    buf = b''; t0 = time.time()
    while time.time() - t0 < seconds:
        b = s.read(s.in_waiting or 1)
        if b:
            buf += b
    for line in reversed(buf.decode('utf-8', 'ignore').split('\n')):
        if not line.startswith('$'):
            continue
        p = line[1:].split(',')
        if len(p) >= 15 and all(x.strip().lstrip('-').isdigit() for x in p[:15]):
            return [int(x) for x in p[:6]], [int(x) for x in p[6:12]], int(p[13])
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--serial', default=None)
    ap.add_argument('--seconds', type=float, default=2.0)
    ap.add_argument('--zero-file', default=os.path.join(ROOT, 'output', 'esp32_zero.json'))
    a = ap.parse_args()

    zero = load_zero() if not os.path.exists(a.zero_file) else json.load(open(a.zero_file))
    if not isinstance(zero, list) or len(zero) != 6:
        zero = [0.0] * 6
    exp = expected_steps(zero)

    print('=' * 62)
    print('中位诊断：零位偏移(mm) =', [round(float(x), 2) for x in zero])
    print('期望中位步数 =', exp, '(固件统一中位 19200 + 偏移)')
    if not a.serial:
        print('离线模式。加 --serial /dev/ttyUSB0 可实测 cur/tgt。')
        return 0

    import serial
    s = serial.Serial(a.serial, 115200, timeout=0.1)
    s.reset_input_buffer()
    frame = build_frame(zero)
    print('发送中位帧 %d 秒...' % a.seconds)
    t0 = time.time(); next_t = t0
    while time.time() - t0 < a.seconds:
        s.write(frame)
        next_t += 0.02
        time.sleep(max(0, next_t - time.time()))
    st = read_status(s, 1.5)
    s.close()
    if not st:
        print('❌ 没收到 $ 状态帧（检查串口/固件）')
        return 1
    cur, tgt, enabled = st
    print('enabled=%d' % enabled)
    print('%-12s %8s %8s %8s  %s' % ('缸', '期望', '实际cur', 'tgt', '判定'))
    bad = 0
    for i in range(6):
        d = cur[i] - exp[i]
        ok = enabled == 1 and abs(d) <= 20
        if not ok:
            bad += 1
        print('%-12s %8d %8d %8d  %s (%+d步)'
              % (NAMES[i], exp[i], cur[i], tgt[i], 'OK' if ok else '异常', d))
    print('=' * 62)
    if bad:
        print('❌ %d 个缸中位异常：')
        print('   - cur 与期望差很大 → 该缸 STEP/DIR 接线或伺服零位问题')
        print('   - enabled=0 → 使能线/极性（改 config.h 的 ENABLE_ACTIVE_LOW）')
        print('   - cur 完全不动 → 该缸脉冲线未接通')
    else:
        print('✅ 六缸中位步数正确；若平台仍歪，需重新做机械调平并点"以此姿态为中位"。')
    return 0 if bad == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
