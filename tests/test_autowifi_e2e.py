#!/usr/bin/env python3
"""test_autowifi_e2e.py — 无硬件端到端验证 ESP32 自主 WiFi 链路。

虚拟ESP32(真实C++算法) + 上位机 monitor + 模拟GTA5遥测：
  遥测 -> C++自主计算 -> $状态 -> 上位机WS -> #A/#N -> 回中
"""
import asyncio
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
PY = sys.executable
PORT = 9100 + os.getpid() % 200

PASS = FAIL = 0


def check(name, cond, detail=''):
    global PASS, FAIL
    if cond:
        PASS += 1; print('  ✅ %s %s' % (name, detail))
    else:
        FAIL += 1; print('  ❌ %s %s' % (name, detail))


def main():
    print('=' * 56)
    print('ESP32 自主WiFi 端到端（虚拟ESP32 + 上位机monitor）')
    print('=' * 56)
    if not shutil.which('g++'):
        print('  跳过（未安装 g++）')
        return 0

    vproc = subprocess.Popen(
        [PY, '-u', os.path.join(ROOT, 'tools', 'virtual_esp32.py'),
         '--tele-port', str(PORT), '--cmd-port', str(PORT + 1),
         '--status-ip', '127.0.0.1', '--status-port', str(PORT + 2),
         '--seconds', '30'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=ROOT)
    mproc = subprocess.Popen(
        [PY, '-u', os.path.join(ROOT, 'host_app.py'), '--mode', 'monitor',
         '--esp32-ip', '127.0.0.1', '--esp32-udp', str(PORT + 1),
         '--status-port', str(PORT + 2), '--port', str(PORT + 10)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=ROOT)
    stop = threading.Event()

    def telemetry():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        i = 0
        while not stop.is_set():
            v = [0.0] * 25
            v[0] = 0.6 * math.sin(i * 0.1)
            v[1] = 0.5 * math.sin(i * 0.07)
            v[6] = 0.4 * math.sin(i * 0.2)
            s.sendto((' '.join(str(x) for x in v)).encode(),
                     ('127.0.0.1', PORT))
            i += 1
            time.sleep(0.02)
        s.close()

    try:
        time.sleep(3)
        threading.Thread(target=telemetry, daemon=True).start()
        time.sleep(1)

        async def run():
            import websockets
            async with websockets.connect('ws://127.0.0.1:%d' % (PORT + 11)) as ws:
                async def state():
                    for _ in range(30):
                        s = json.loads(await asyncio.wait_for(ws.recv(), 3))
                        if 'hw' in s:
                            return s
                    return None
                s = await state()
                check('状态链路', s is not None and s['mode'] == 'monitor'
                      and s['connected'] and s['hw']['frames'] > 0,
                      'frames=%s' % (s['hw']['frames'] if s else None))
                await ws.send(json.dumps({'cmd': 'esp32_cmd', 'text': '#A'}))
                moved = False
                for _ in range(60):
                    s = await state()
                    if s and abs(s['hw']['cur'][0] - 19200) > 100:
                        moved = True
                        break
                    await asyncio.sleep(0.1)
                check('自主模式产生位移', moved,
                      'cur0=%d' % (s['hw']['cur'][0] if s else -1))
                await ws.send(json.dumps({'cmd': 'neutral_all'}))
                centered = False
                for _ in range(60):
                    s = await state()
                    if s and abs(s['hw']['cur'][0] - 19200) <= 20:
                        centered = True
                        break
                    await asyncio.sleep(0.1)
                check('回中指令生效', centered,
                      'cur0=%d' % (s['hw']['cur'][0] if s else -1))
        asyncio.run(run())
    finally:
        stop.set()
        for p in (vproc, mproc):
            p.terminate()
            try:
                p.wait(timeout=3)
            except Exception:
                p.kill()

    print('\n' + '=' * 56)
    print('结果: %d PASS, %d FAIL' % (PASS, FAIL))
    print('=' * 56)
    return 0 if FAIL == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
