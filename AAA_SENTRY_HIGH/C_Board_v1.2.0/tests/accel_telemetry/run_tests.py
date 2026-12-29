"""Exercise production DM parser and acceleration forwarding with fake CAN/time."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
user = root / 'User_Files'
dm = user / '2_Module/IMU/DM_IMU'
board = (user / '4_Interaction/ita_board_link.cpp').read_text(encoding='utf-8')
start = board.index('void Class_Board_Link::TIM_10ms_Send_Accel()')
end = board.index('void Class_Board_Link::Send_Big_Yaw_Command_Frame', start)
cxx = shutil.which('g++')
assert cxx
env = os.environ.copy()
env['PATH'] = str(Path(cxx).parent) + os.pathsep + env['PATH']
with tempfile.TemporaryDirectory(prefix='dm-accel-') as name:
    temp = Path(name)
    (temp/'drv_can.h').write_text('''#pragma once
#include <cstdint>
struct CAN_HandleTypeDef {};
uint8_t CAN_Send_Data(CAN_HandleTypeDef*, uint16_t, uint8_t*, uint16_t);
uint32_t HAL_GetTick();
inline uint32_t __get_PRIMASK() { return 0; }
inline void __disable_irq() {}
inline void __set_PRIMASK(uint32_t) {}
#define HAL_OK 0
''')
    (temp/'stm32f4xx_hal.h').write_text('#include "drv_can.h"\n')
    (temp/'forward.inc').write_text(board[start:end], encoding='utf-8')
    binary = temp/'test.exe'
    subprocess.run([cxx, '-std=c++14', '-Wall', '-Wextra', '-Werror', '-O2',
                    '-I'+str(temp), '-I'+str(dm), str(dm/'mod_DM_IMU.cpp'),
                    str(Path(__file__).with_name('test.cpp')), '-o', str(binary)], check=True, env=env)
    subprocess.run([str(binary)], check=True, env=env)
