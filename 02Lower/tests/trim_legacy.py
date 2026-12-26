"""Optional historical nav_track check. The old replay expects physical body-left.
Expose a host-only conversion from driver direction to that test's output API.
Does not change the segment handler, controller, compiler defines or original tests.
"""
from pathlib import Path
import sys, subprocess, shutil
fw=Path(__file__).resolve().parents[1]
upper=Path(sys.argv[1]).resolve(strict=True)
out=fw/'tests/_build'
out.mkdir(exist_ok=True)
source=out/'legacy_body.c'
source.write_text('''#define test_board_service driver_service
#include "test_nav_board.c"
#undef test_board_service
#include "config/config_app.h"
EXPORT void test_board_service(uint32_t ms, uint8_t stopped, uint8_t allowed, nav_output_t *out)
{
    driver_service(ms,stopped,allowed,out);
    out->left /= NAV_LATERAL_COMMAND_SIGN;
    /* Legacy plant integrates -last_command.yaw, while current positive
     * yaw and the field both denote counterclockwise rotation. */
    out->yaw /= -NAV_YAW_COMMAND_SIGN;
}
''',encoding='ascii')
cc=shutil.which('gcc') or r'C:\msys64\mingw64\bin\gcc.exe'
subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-DTEST_RK_DMA_QUEUE','-O2','-shared',
                '-Itests','-Itests/mocks_rk','-IAPP/include','tests/_build/legacy_body.c',
                'APP/nav/nav_track.c','APP/nav/nav_yaw_control.c','APP/nav/ops_segment.c',
                'APP/nav/segment_route.c','APP/rk/rk_rx.c','APP/rk/rk_protocol.c','-lm',
                '-o','tests/_build/legacy_body.dll'],cwd=fw,check=True)
subprocess.run([sys.executable,'-B','tests/test_nav_end_to_end.py',str(out/'legacy_body.dll'),
                str(upper),str(out/'legacy-upload.json')],cwd=fw,check=True)
subprocess.run([sys.executable,'-B',str(upper/'src/upper_nav.py'),'--selftest'],cwd=fw,check=True)
