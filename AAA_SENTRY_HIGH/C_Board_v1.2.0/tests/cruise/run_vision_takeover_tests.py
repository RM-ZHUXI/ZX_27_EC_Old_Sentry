"""Compile the real HIGH allocator and LOW velocity helpers on a host C++ compiler.

Usage: python run_vision_takeover_tests.py --high-root <C_Board_v1.2.0>
       --low-root <AAA_SENTRY_LOW> --build <scratch-dir> --cxx <g++>
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--high-root', type=Path, required=True)
p.add_argument('--low-root', type=Path, required=True)
p.add_argument('--build', type=Path, required=True)
p.add_argument('--cxx', default='g++')
p.add_argument('--allocator-source', type=Path, help='Optional staged allocator for pre-install regression checks')
a = p.parse_args()
cxx = shutil.which(a.cxx) or a.cxx
env = os.environ.copy()
env['PATH'] = str(Path(cxx).parent) + os.pathsep + env.get('PATH', '')
h = a.high_root.resolve() / 'User_Files'
l = a.low_root.resolve() / 'Soilder/User_File'
g = h / '3_Robot/Gimbal'
source = a.allocator_source.resolve() if a.allocator_source else g / 'rbt_dual_yaw_allocator.cpp'
a.build.mkdir(parents=True, exist_ok=True)
exe = (a.build / 'vision_takeover_test.exe').resolve()
subprocess.run([str(x) for x in [cxx, '-std=c++14', '-Wall', '-Wextra', '-Werror',
    '-O2', '-static', '-I' + str(g), '-I' + str(h / '5_Task'),
    '-I' + str(l / '4_Interaction'), Path(__file__).with_name('vision_takeover_test.cpp'),
    source, '-o', exe]], env=env, check=True)
subprocess.run([str(exe)], env=env, check=True)
