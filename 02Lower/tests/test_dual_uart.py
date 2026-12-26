"""Host-side proof for UART4/USART1 receive, ACK routing and owner arbitration."""
import ctypes as C
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]
UPPER = ROOT.parent.parent / 'upper'
sys.path.insert(0, str(UPPER / 'src'))

from rk import rk_protocol as R
from nav import nav_wire as W


def _bytes_buffer(data):
    return C.create_string_buffer(bytes(data), len(data))


def main():
    library = Path(sys.argv[1] if len(sys.argv) > 1 else
                   ROOT / 'tests/_build/nav_board.dll')
    lib = C.CDLL(str(library))
    lib.test_board_init.argtypes = []
    lib.test_board_poll.argtypes = []
    lib.test_board_rx.argtypes = [C.c_char_p, C.c_uint16, C.c_uint8]
    lib.test_board_debug_rx.argtypes = [C.c_char_p, C.c_uint16, C.c_uint8]
    lib.test_board_tx.argtypes = [C.c_void_p, C.c_uint16]
    lib.test_board_tx.restype = C.c_uint16
    lib.test_board_debug_tx.argtypes = [C.c_void_p, C.c_uint16, C.c_uint32]
    lib.test_board_debug_tx.restype = C.c_uint16
    lib.test_board_command_vx.argtypes = [C.c_uint32]
    lib.test_board_command_vx.restype = C.c_int32
    lib.test_board_uart_error.argtypes = []
    lib.test_board_tx_regression.argtypes = []
    lib.test_board_send_ops_text.argtypes = [C.c_char_p, C.c_uint8]
    lib.test_board_gripper_cal_state.argtypes = []
    lib.test_board_gripper_cal_state.restype = C.c_uint32
    lib.test_board_gripper_cal_speed.argtypes = []
    lib.test_board_gripper_cal_speed.restype = C.c_uint32
    lib.test_board_gripper_cal_values.argtypes = [C.c_uint8]
    lib.test_board_gripper_cal_values.restype = C.c_uint32

    def send(data, debug=False):
        buf = _bytes_buffer(data)
        (lib.test_board_debug_rx if debug else lib.test_board_rx)(
            buf, len(data), 1)
        lib.test_board_poll()

    def drain(debug=False, now=1000):
        buf = C.create_string_buffer(8192)
        if debug:
            size = lib.test_board_debug_tx(buf, 8192, now)
        else:
            size = lib.test_board_tx(buf, 8192)
        return buf.raw[:size]

    lib.test_board_init()

    # Both ports accept sequence 1 independently and ACK on the same port.
    reset = R.build_frame(R.MSG_SERVICE_RESET, 1, b'\x5a\xa5')
    send(reset, debug=True)
    debug_ack = drain(debug=True)
    primary_ack = drain(debug=False)
    frame = R.parse_frame(debug_ack)
    assert frame and frame[0] == W.ACK, (
        debug_ack.hex(), primary_ack.hex())
    assert frame[2] == 1 and frame[1] == bytes((1, 0, R.MSG_SERVICE_RESET, 0))
    assert not primary_ack

    send(reset, debug=False)
    primary_ack = drain(debug=False)
    frame = R.parse_frame(primary_ack)
    assert frame and frame[0] == W.ACK
    assert frame[2] == 1 and frame[1] == bytes((1, 0, R.MSG_SERVICE_RESET, 0))

    def arm_payload(op, point=0, word8=0):
        payload = bytearray(16)
        payload[0] = op
        payload[1] = point
        struct.pack_into('<H', payload, 8, word8)
        return bytes(payload)

    send(R.build_frame(R.MSG_ARM_CMD, 2, arm_payload(21)), debug=True)
    assert lib.test_board_gripper_cal_state() >> 24 == 1

    send(
        R.build_frame(R.MSG_ARM_CMD, 3, arm_payload(23, point=1)),
        debug=True,
    )
    state = lib.test_board_gripper_cal_state()
    assert state >> 24 == 3 and (state >> 16) & 0xFF == 1

    points = bytearray(16)
    points[0] = 24
    points[1] = 7
    struct.pack_into('<HHH', points, 4, 700, 900, 1100)
    send(R.build_frame(R.MSG_ARM_CMD, 4, points), debug=True)
    assert lib.test_board_gripper_cal_state() >> 24 == 4
    assert [
        lib.test_board_gripper_cal_values(i) for i in range(3)
    ] == [700, 900, 1100]

    send(
        R.build_frame(
            R.MSG_ARM_CMD, 5, arm_payload(20, point=2, word8=500)
        ),
        debug=True,
    )
    state = lib.test_board_gripper_cal_state()
    assert state >> 24 == 5 and (state >> 16) & 0xFF == 2
    assert lib.test_board_gripper_cal_speed() == 500

    lib.test_board_send_ops_text(b'PING', 4)
    primary_text = R.parse_frame(drain(debug=False))
    debug_text = R.parse_frame(drain(debug=True))
    assert primary_text and debug_text
    assert primary_text[0] == debug_text[0] == R.MSG_OPS_TEXT
    assert primary_text[1] == debug_text[1] == b'PING'

    # The first live velocity source owns manual motion. A simultaneous motion
    # request from the other UART must not overwrite it.
    send(R.build_velocity_frame(1, 80, 0, 0, True, False), debug=True)
    assert lib.test_board_command_vx(1000) == 80
    send(R.build_velocity_frame(1, 120, 0, 0, True, False), debug=False)
    assert lib.test_board_command_vx(1000) == 80

    # A rejected request from the other port cannot latch the owner off.
    send(R.build_velocity_frame(2, 90, 0, 0, True, False), debug=True)
    assert lib.test_board_command_vx(1000) == 90
    send(R.build_velocity_frame(2, 0, 0, 0, True, False), debug=False)
    assert lib.test_board_command_vx(1000) == 90
    send(R.build_velocity_frame(3, 0, 0, 0, False, False), debug=True)
    assert lib.test_board_command_vx(1000) == 0x7FFFFFFF

    send(R.build_velocity_frame(3, 120, 0, 0, True, False))
    lib.test_board_uart_error()
    assert lib.test_board_command_vx(1020) == 120
    lib.test_board_poll()
    assert lib.test_board_command_vx(1120) == 120
    assert lib.test_board_command_vx(1201) == 0x7FFFFFFF
    send(R.build_velocity_frame(4, 140, 0, 0, True, False))
    assert lib.test_board_command_vx(1201) == 140
    lib.test_board_tx_regression()
    lib.test_board_init()
    send(R.build_frame(R.MSG_ARM_CMD, 1, struct.pack('<BBxxiHHI', 29, 2, 5000, 0, 0, 0)))
    assert lib.test_last_gate() == 5000
    print("PASS UART ARM_CMD op=29 axis=2 target_cmm=5000 and 0x86 Z/R CRC + gate echo")

    print(
        'PASS dual UART receive, independent sequence, ACK demux, '
        'motion owner and gripper calibration commands'
    )


if __name__ == '__main__':
    main()
