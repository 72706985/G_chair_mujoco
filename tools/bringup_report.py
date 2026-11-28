#!/usr/bin/env python3
"""bringup_report.py — 汇总代码就绪证据、硬件映射与人工清单，生成 Markdown 报告。"""
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')


def sh(cmd, cwd=None):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, cwd=cwd or ROOT,
                              timeout=600).stdout.strip()
    except Exception as e:
        return str(e)


def main():
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out_dir = os.path.join(ROOT, 'output', 'reports')
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, 'bringup_%s.md' % stamp)

    pre = sh(['bash', os.path.join(ROOT, 'run.sh'), 'preflight'])
    git_sha = sh(['git', 'rev-parse', '--short', 'HEAD'])
    git_status = sh(['git', 'status', '-sb'])
    remote = sh(['gh', 'api', 'repos/Wooohaaa/G_chair_mujoco/commits/master',
                 '--jq', '.sha[0:7]'])
    fw = open(os.path.join(ROOT, 'G_chair_esp32', 'include', 'config.h'),
              encoding='utf-8').read()
    import re
    ver = re.search(r'#define\s+FW_VERSION\s+"([^"]+)"', fw)
    div = re.search(r'#define\s+MAP_DIVISOR\s+([0-9.]+)f', fw)

    txt = ['# G_chair 上电前就绪报告', '',
           '生成时间: %s' % time.strftime('%Y-%m-%d %H:%M:%S'), '',
           '## 代码状态', '',
           '- 本地 HEAD: `%s`' % git_sha,
           '- 远端 HEAD: `%s`' % remote,
           '- git 状态: `%s`' % git_status.splitlines()[0] if git_status else '- git 状态: 未知',
           '- 固件版本: `%s`' % (ver.group(1) if ver else '未知'),
           '- 换算除数: `%s`' % (div.group(1) if div else '未知'), '',
           '## 自动预检', '', '```']
    txt.append(pre)
    txt += ['```', '', '## 人工必做（硬件）', '',
            '1. 共地: ESP32 GND ↔ 伺服 24V-',
            '2. 信号线串 2.2kΩ;使能 GPIO12 → 所有 DB25-2',
            '3. 伺服参数(日鼎 PN-01/02/04/41, 位置模式)',
            '4. 先不上电,核对 `G_chair_hw/HARDWARE_MAP.md` 的通道映射',
            '5. 上电后串口 `#V` 确认版本/除数,再 `#J<轴>,300` 逐轴点动',
            '6. 空载 → 单缸带载 → 六轴;急停按钮随时可及', '',
            '## 相关文档', '',
            '- `G_chair_hw/HARDWARE_MAP.md` 实物映射与点动记录',
            '- `G_chair_esp32/AUTOPILOT_WIFI.md` 自主 WiFi 模式',
            '- `PROTOCOL.md` 帧格式与时序', '']
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(txt))
    print('报告已保存: %s' % path)
    print('\n'.join(txt[:12]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
