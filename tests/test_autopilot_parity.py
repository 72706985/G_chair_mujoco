#!/usr/bin/env python3
"""test_autopilot_parity.py — 验证 ESP32 C++ 自主算法与上位机 Python 管线一致。

需要 g++（缺失则跳过，退出 0）。把 autopilot.h 在主机端编译，喂真实遥测，
逐帧比较 C++ 与 MotionPipeline 的 6 缸位移。
"""
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
FW = os.path.join(ROOT, 'G_chair_esp32')
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'G_chair_mujoco'))
sys.path.insert(0, os.path.join(ROOT, 'G_chair_sim'))

from motion_pipeline import MotionPipeline
from config import TELEMETRY_CHANNELS

PASS = FAIL = 0


def check(name, cond, detail=''):
    global PASS, FAIL
    if cond:
        PASS += 1; print('  ✅ %s %s' % (name, detail))
    else:
        FAIL += 1; print('  ❌ %s %s' % (name, detail))


def main():
    print('=' * 56)
    print('ESP32 C++ 自主算法 ↔ 上位机 Python 管线一致性')
    print('=' * 56)
    compiler = shutil.which('g++')
    if not compiler:
        print('  跳过（未安装 g++）')
        return 0

    with tempfile.TemporaryDirectory() as td:
        exe = os.path.join(td, 'autopilot_test')
        r = subprocess.run([
            compiler, '-O2', '-I' + os.path.join(FW, 'tests', 'host_stub'),
            '-I' + os.path.join(FW, 'src'),
            os.path.join(FW, 'tests', 'autopilot_host.cpp'), '-o', exe],
            capture_output=True, text=True)
        check('主机端编译', r.returncode == 0, r.stderr.strip()[:120])
        if r.returncode != 0:
            return 1

        csv = os.path.join(ROOT, 'G_chair_mujoco', 'output', 'raw_telemetry.csv')
        data = np.loadtxt(csv, delimiter=',', skiprows=1)[:400]
        inp = '\n'.join('%.6f %.6f %.6f %.6f' % (x[0], x[1], x[2], x[6])
                        for x in data) + '\n'
        out = subprocess.run([exe], input=inp, text=True, capture_output=True)
        check('C++运行', out.returncode == 0, out.stderr.strip()[:120])
        if out.returncode != 0:
            return 1
        cpp = np.array([[float(v) for v in l.split()]
                        for l in out.stdout.strip().split('\n')])

    # Python 侧关闭限速器（C++ 只做 110mm/s 目标限速，不复制自适应前瞻）
    mp = MotionPipeline(max_speed=0)
    py = np.array([mp.pose_and_disp(
        {k: float(row[j]) for j, k in enumerate(TELEMETRY_CHANNELS)}, 0.02)[1]
        for row in data])
    check('帧数一致', cpp.shape == py.shape,
          'C++=%s Python=%s' % (cpp.shape, py.shape))
    if cpp.shape != py.shape:
        return 1
    err = np.abs(cpp - py)
    check('位移误差<0.01mm', err.max() < 0.01,
          '最大 %.6fmm 平均 %.6fmm' % (err.max(), err.mean()))

    # UDP 遥测文本解析：正常 / 逗号 / 缺通道 / NaN
    with tempfile.TemporaryDirectory() as td2:
        exe2 = os.path.join(td2, 'parse_test')
        r2 = subprocess.run([
            compiler, '-O2', '-I' + os.path.join(FW, 'tests', 'host_stub'),
            '-I' + os.path.join(FW, 'src'),
            os.path.join(FW, 'tests', 'autopilot_parse_host.cpp'), '-o', exe2],
            capture_output=True, text=True)
        check('解析测试编译', r2.returncode == 0, r2.stderr.strip()[:120])
        vals = ['0'] * 25
        vals[0] = '0.5'; vals[1] = '-0.25'; vals[2] = '0.1'; vals[6] = '1.2'
        good = ' '.join(vals)
        lines = [good, good.replace(' ', ','), ' '.join(vals[:20]),
                 good.replace('0.5', 'nan', 1)]
        out2 = subprocess.run([exe2], input='\n'.join(lines) + '\n',
                              text=True, capture_output=True)
        rows = [l.split() for l in out2.stdout.strip().split('\n')]
        check('遥测解析正常/逗号', len(rows) >= 2
              and rows[0][0] == '1' and rows[1][0] == '1'
              and abs(float(rows[0][1]) - 0.5) < 1e-4
              and abs(float(rows[1][4]) - 1.2) < 1e-4,
              str(rows[:2]))
        check('缺通道/NaN被拒', len(rows) >= 4
              and rows[2][0] == '0' and rows[3][0] == '0',
              str(rows[2:4]))

    print('\n' + '=' * 56)
    print('结果: %d PASS, %d FAIL' % (PASS, FAIL))
    print('=' * 56)
    return 0 if FAIL == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
