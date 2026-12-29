"""Host regression for spin ramp, feedback compensation and USART1 FireWater.
Usage: python tests/chassis_spin_uart/run_tests.py --cxx /path/to/g++
"""
from pathlib import Path
import argparse
import os
import re
import shutil
import subprocess
import tempfile

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--cxx', default=shutil.which('g++'))
p.add_argument('--support-root', type=Path, help='Original source root when testing a partial staged tree')
args = p.parse_args()
if not args.cxx:
    p.error('Pass --cxx with a C++14 host compiler')
root = Path(__file__).resolve().parents[2]
user = root / 'Soilder/User_File'
ch = user / '3_Chariot/1_Module/Chassis'
it = user / '4_Interaction'
robot = (it / 'ita_robot.cpp').read_text(encoding='utf-8')
chassis = (ch / 'crt_chassis.cpp').read_text(encoding='utf-8')
header = (ch / 'crt_chassis.h').read_text(encoding='utf-8')
uart = (user / '1_Middleware/1_Driver/UART/drv_uart.cpp').read_text(encoding='utf-8')

# Keep the host tests connected to the actual control path and configuration.
assert re.search(r'#define\s+USER_BIG_YAW_SPIN_FEEDFORWARD_GAIN\s+\(1\.0f\)', header)
assert 'USER_BIG_YAW_SPIN_FEEDFORWARD_ACCEL_RAD_S2' not in robot + header
assert chassis.index('std::fabs(m_target_vw) < m_deadzone') < chassis.index('Chassis_Spin_Ramp::Step')
assert 'm_rotation_ramp_enabled && !Big_Yaw_Frame_Transform_Blocked' in chassis
assert 'Chassis_Body_Output_Forward_Mps = m_translation_forward_mps;' in chassis
assert 'Chassis_Body_Output_Left_Mps = m_translation_left_mps;' in chassis
assert chassis.index('Chassis_Wheel_Feedback::Estimate_Body_Twist') < chassis.index('if (!m_control_enabled')
assert 'Robot::chassis.Set_Control_Enabled(' in robot
assert 'Chassis_Body_Control::Step_Translation' in chassis
assert 'Chassis_Body_Feedback_Forward_Mps, Chassis_Body_Feedback_Left_Mps' in chassis
assert chassis.index('m_IMU_Board.RTOS_IMU_1ms_Sampling_Task();') < chassis.index('m_IMU_Board.RTOS_IMU_1ms_EKF_Callback();')
assert 'selected_source == Chassis_Command_Source_SPIN_CCW || selected_source == Chassis_Command_Source_RC' in robot
block = robot[robot.index('const bool wheel_feedback_valid ='):robot.index('float relative_omega_rad_s')]
assert 'Chassis_Body_Feedback_Wz_Rad_S' in block
assert 'Chassis_Body_Output_Wz_Rad_S' not in block
assert 'Slew_Rate' not in block
assert robot.index('chassis.TIM_1ms_Calculate_PeriodElapsedCallback();') < robot.index('    Update_Big_Yaw_Control_1ms();') < robot.index('    Send_Chassis_UART1_Telemetry();')
assert re.search(r'if \(huart->Instance == USART1\)\s*\{\s*HAL_UART_AbortReceive\(huart\);\s*\} else \{\s*HAL_UART_DMAStop\(huart\);', uart)
print('PASS: production dataflow, safety gating, unity gain and UART receive isolation', flush=True)

start = robot.index('static void Send_Chassis_UART1_Telemetry()')
end = robot.index('\nvolatile float debug_left_x', start)
sender = robot[start:end]
start = header.index('    bool Wheel_Feedback_Fresh(')
fresh = header[start:header.index('\n    }', start)+6]
timeout = re.search(r'#define\s+USER_CHASSIS_WHEEL_FEEDBACK_TIMEOUT_MS\s+\d+U', header).group()
for i, (motor, can_id) in enumerate(zip(('x_p','x_m','y_p','y_m'), ('201','203','202','204'))):
    assert f'motor_{motor}.Init(&hcan1, Motor_DJI_ID_0x{can_id},' in robot
    assert f'm_motors[{i}] = &{motor};' in chassis
    assert re.search(rf'motor_{motor}\.CAN_RxCpltCallback\([^;]+;\s*chassis.Notify_Wheel_Feedback\({i}U,', robot)

assert 'Robot::chassis.m_IMU_Board' in sender
imu = (user / '2_Device/BMI088/imu.cpp').read_text(encoding='utf-8')
start = imu.index('void Class_Board_IMU::RTOS_IMU_1ms_EKF_Callback(')
callback = imu[start:imu.index('\n}', start)+2]
env = os.environ.copy()
env['PATH'] = str(Path(args.cxx).resolve().parent) + os.pathsep + env['PATH']
with tempfile.TemporaryDirectory(prefix='chassis-spin-uart-') as temp:
    temp = Path(temp)
    (temp / 'telemetry_sender_under_test.inc').write_text(sender, encoding='utf-8')
    (temp / 'wheel_fresh_under_test.inc').write_text(timeout + '\n' + fresh, encoding='utf-8')
    (temp / 'imu_tick_under_test.inc').write_text(callback, encoding='utf-8')
    command = [args.cxx, '-std=c++14', '-Wall', '-Wextra', '-Werror', '-O2',
               '-I' + str(ch), '-I' + str(it), '-I' + str(temp)]
    if args.support_root:
        command += ['-I' + str(args.support_root / 'Soilder/User_File/3_Chariot/1_Module/Chassis')]
    binary = temp / ('test.exe' if os.name == 'nt' else 'test')
    command += [str(Path(__file__).with_name('control_test.cpp')), '-o', str(binary)]
    subprocess.run(command, check=True, env=env)
    subprocess.run([str(binary)], check=True, env=env)
