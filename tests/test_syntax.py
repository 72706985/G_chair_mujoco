#!/usr/bin/env python3
"""test_syntax.py — 全仓库脚本语法检查（Python/JS/shell）。"""
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
PY = sys.executable
PASS = FAIL = 0


def check(name, cond, detail=''):
    global PASS, FAIL
    if cond:
        PASS += 1; print('  ✅ %s %s' % (name, detail))
    else:
        FAIL += 1; print('  ❌ %s %s' % (name, detail))


def files(ext):
    out = []
    for root, dirs, names in os.walk(ROOT):
        dirs[:] = [d for d in dirs if d not in ('.venv', '.git', '__pycache__')]
        for n in names:
            if n.endswith(ext):
                out.append(os.path.join(root, n))
    return out


def main():
    print('=' * 50)
    print('仓库脚本语法检查')
    print('=' * 50)
    py = files('.py')
    bad = []
    for f in py:
        r = subprocess.run([PY, '-m', 'py_compile', f], capture_output=True)
        if r.returncode != 0:
            bad.append(os.path.relpath(f, ROOT))
    check('Python语法', not bad, '%d 文件, 失败: %s' % (len(py), bad[:3]))

    js = files('.js')
    if shutil.which('node') and js:
        bad = []
        for f in js:
            r = subprocess.run(['node', '--check', f], capture_output=True)
            if r.returncode != 0:
                bad.append(os.path.relpath(f, ROOT))
        check('JS语法', not bad, '%d 文件, 失败: %s' % (len(js), bad[:3]))
    else:
        print('  跳过 JS 检查（无 node 或无文件）')

    sh = files('.sh')
    bad = []
    for f in sh:
        r = subprocess.run(['bash', '-n', f], capture_output=True)
        if r.returncode != 0:
            bad.append(os.path.relpath(f, ROOT))
    check('Shell语法', not bad, '%d 文件, 失败: %s' % (len(sh), bad[:3]))

    print('\n' + '=' * 50)
    print('结果: %d PASS, %d FAIL' % (PASS, FAIL))
    print('=' * 50)
    return 0 if FAIL == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
