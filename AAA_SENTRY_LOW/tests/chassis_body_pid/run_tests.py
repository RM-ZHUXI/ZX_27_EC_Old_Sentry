"""Compile production chassis/PID code with host-only peripheral stubs.

Usage: python tests/chassis_body_pid/run_tests.py --cxx C:/msys64/mingw64/bin/g++.exe
"""
from pathlib import Path
import argparse
import os
import re
import shutil
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cxx', default=shutil.which('g++'))
args = parser.parse_args()
if not args.cxx:
    parser.error('A host C++14 compiler is required')
root = Path(__file__).resolve().parents[2]
user = root / 'Soilder/User_File'
ch = user / '3_Chariot/1_Module/Chassis'
pid = user / '1_Middleware/2_Algorithm/PID'
robot = (user / '4_Interaction/ita_robot.cpp').read_text(encoding='utf-8')
assert robot.count('Motor_DJI_Control_Method_CURRENT);') >= 4
gate = robot[robot.index('Robot::chassis.Set_Control_Enabled('):]
gate = gate[:gate.index(');')]
for name in ('RC', 'SPIN_CCW', 'NUC'):
    assert 'selected_source == Chassis_Command_Source_' + name in gate
assert 'NAV_WAIT' not in gate and 'STOPPED' not in gate

def without_includes(path):
    # The full production declarations and function bodies remain unchanged.
    return re.sub(r'^\s*#(?:include[^\n]*|pragma once)\n', '',
                  path.read_text(encoding='utf-8'), flags=re.MULTILINE)

env = os.environ.copy()
env['PATH'] = str(Path(args.cxx).resolve().parent) + os.pathsep + env['PATH']
with tempfile.TemporaryDirectory(prefix='chassis-body-pid-') as directory:
    temp = Path(directory)
    (temp / 'pid_under_test.inc').write_text(
        without_includes(pid / 'alg_pid.h') + '\n' + without_includes(pid / 'alg_pid.cpp'), encoding='utf-8')
    (temp / 'chassis_under_test.inc').write_text(
        without_includes(ch / 'crt_chassis.h') + '\n' + without_includes(ch / 'crt_chassis.cpp'), encoding='utf-8')
    binary = temp / ('body_test.exe' if os.name == 'nt' else 'body_test')
    command = [args.cxx, '-std=c++14', '-Wall', '-Wextra', '-Werror', '-O2',
               '-I' + str(temp), '-I' + str(ch),
               str(Path(__file__).with_name('control_test.cpp')), '-o', str(binary)]
    subprocess.run(command, env=env, check=True)
    subprocess.run([str(binary)], env=env, check=True)
