#!/usr/bin/env python3
"""analyze_autonomous.py — 分析 monitor 模式录制的 ESP32 状态日志。

输入 output/autonomous_log.csv（t, cur0..5, tgt0..5, hwlimit, hwlatch, hwestop, hwenabled）
输出：时长/帧率、每缸跟踪误差(RMS/最大)、缸速、限位/急停事件。
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        ROOT, 'output', 'autonomous_log.csv')
    if not os.path.exists(path):
        print('找不到 %s' % path)
        return 1
    with open(path, encoding='utf-8', errors='ignore') as f:
        header = f.readline().strip()
    if header.startswith('t,leg0'):
        print('这是上位机运行日志，请用 ./run.sh analyze 分析；')
        print('自主模式日志请用 monitor 模式录制（t,cur0..5,tgt0..5,...）。')
        return 1
    d = np.loadtxt(path, delimiter=',', skiprows=1)
    if d.ndim == 1:
        d = d.reshape(1, -1)
    if d.shape[1] < 17:
        print('字段数不足: 需要17列(t+cur6+tgt6+4状态), 实际%d' % d.shape[1])
        return 1
    t = d[:, 0]
    cur = d[:, 1:7]
    tgt = d[:, 7:13]
    lim = d[:, 13]
    latch = d[:, 14]
    estop = d[:, 15]

    dur = t[-1] - t[0]
    hz = len(t) / max(dur, 0.01)
    err = cur - tgt
    step_mm = 0.005
    speed = np.abs(np.diff(cur, axis=0)) / np.maximum(np.diff(t)[:, None], 1e-6) * step_mm

    print('=' * 60)
    print('自主模式运行分析: %s' % os.path.basename(path))
    print('  时长 %.1fs, %d帧, 平均 %.1fHz' % (dur, len(t), hz))
    print('\n[1] 跟踪误差（实际cur vs 目标tgt）')
    print('  缸    RMS(mm)   MAX(mm)   范围(mm)')
    for i in range(6):
        print('  %d    %7.3f   %7.3f   [%+.1f,%+.1f]'
              % (i, np.sqrt(np.mean(err[:, i] ** 2)),
                 np.max(np.abs(err[:, i])),
                 cur[:, i].min() * step_mm, cur[:, i].max() * step_mm))
    print('\n[2] 缸速（由cur差分）')
    print('  P50 %.0f  P95 %.0f  MAX %.0f mm/s (上限110)'
          % (np.percentile(speed, 50), np.percentile(speed, 95), speed.max()))
    if speed.max() > 115:
        print('  ⚠️ 超过115mm/s：检查固件命令层限速是否生效')
    print('\n[3] 安全事件')
    print('  限位触发帧 %d, 限位锁存帧 %d, 急停帧 %d'
          % (int((lim > 0).sum()), int((latch > 0).sum()), int((estop > 0).sum())))
    print('=' * 60)
    return 0


if __name__ == '__main__':
    sys.exit(main())
