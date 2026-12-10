"""Compile the actual chassis, X wheel inverse kinematics and speed transactions with mocked hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
cc = os.environ.get('CC') or shutil.which('gcc') or r'C:\msys64\mingw64\bin\gcc.exe'
with tempfile.TemporaryDirectory(prefix='x_velocity_') as tmp:
    exe = Path(tmp) / 'velocity_test.exe'
    for axes in (1, 0):
        subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-O2', '-flto',
                        '-ffunction-sections', '-Wl,--gc-sections', '-DTEST_POSITION_BUS_DELAY', f'-DOPS_COORD_USE_DISPLAY={axes}',
                        '-IAPP/include',
                        '-Itests/mocks_rk', 'tests/test_chassis_velocity.c',
                        'APP/motor_bus/motor_bus_chassis.c', '-lm', '-o', str(exe)], cwd=root, check=True)
        subprocess.run([str(exe)], check=True)
