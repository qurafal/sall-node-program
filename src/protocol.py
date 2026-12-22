from enum import IntEnum, Enum


class Command(IntEnum):
    CMD_INIT = 0x10
    ACK_INIT_OK = 0x11
    CMD_SET_STREAM = 0x30
    ACK_TRANSITION = 0x31
    ACK_CLEARED = 0x32
    ACK_REJECTED = 0xFF
    CMD_HEARTBEAT = 0x40
    CMD_RESYNC = 0x50
    CMD_MANUAL_SET = 0x60
    CMD_UTILS = 0x02
    CMD_CAM_HOME = 0x70   # Raspi->ESP32, payload kosong: homing ke limit switch (pos 0)
    CMD_CAM_GOTO = 0x71   # Raspi->ESP32, payload 1 byte target_pos 0..7
    ACK_CAM_DONE = 0x72   # ESP32->Raspi, payload 1 byte current_pos 0..7
    ACK_CAM_ERROR = 0x73  # ESP32->Raspi, payload 1 byte error_code


class CamErrorCode(IntEnum):
    NOT_HOMED = 0x01
    BUSY = 0x02
    BAD_TARGET = 0x03
    TIMEOUT = 0x04
    STALL = 0x05
    WRONG_WAY = 0x06
    LIMIT_MISS = 0x07


def decode_cam_error(code: int) -> str:
    try:
        return CamErrorCode(code).name
    except Exception:
        return f"UNKNOWN(0x{int(code) & 0xFF:02X})"


class MasterState(str, Enum):
    INIT_CLOUD = "INIT_CLOUD"
    INIT_HARDWARE = "INIT_HARDWARE"
    RE_EVALUATE = "RE_EVALUATE"
    STREAM_TRANSITION = "STREAM_TRANSITION"
    ACTIVE_FLOW = "ACTIVE_FLOW"
    PREEMPTION = "PREEMPTION"
    FAULT = "FAULT"
    MANUAL = "MANUAL"


class ManualColor(IntEnum):
    RED = 0x00
    YELLOW = 0x01
    GREEN = 0x02
    OFF = 0x03


class UtilsCmd(IntEnum):
    UTILS_HELP = 0x01
    UTILS_SIMULATE_ON = 0x02
    UTILS_SIMULATE_OFF = 0x03


HEADER_BYTES = bytes([0xAB, 0xCD, 0xFF])

DIRECTIONS = ("N", "S", "E", "W")


# ---------------------------------------------------------------------------
# Wire format (byte-for-byte, verified against ESP32-S3 slave firmware)
# ---------------------------------------------------------------------------
# Frame layout:  <HEADER 3> <LEN 1> <CMD 1> <PAYLOAD ...>
#   HEADER = 0xAB 0xCD 0xFF
#   LEN    = 1 + len(PAYLOAD)   (counts CMD byte + PAYLOAD; NOT the header)
#   CMD    = Command enum value (e.g. CMD_INIT=0x10, CMD_SET_STREAM=0x30)
#   PAYLOAD= command-specific bytes (see encode_init / encode_set_stream)
# There is NO trailing checksum/CRC byte.
#
# CMD_INIT payload layout (0-indexed within PAYLOAD):
#   [0]      y_sec            u8  yellow clearance seconds
#   [1]      r_sec            u8  red clearance seconds
#   [2..9]   conflict_matrix  8 bytes, one bitmask per stream 0..7
#                              bit 0 = S0, bit 1 = S1, ... bit 7 = S7  (1 << col)
#                              diagonal self-conflict bits always cleared
#   [10]     enabled_mask     u8  bitmask of streams yang diizinkan menyala
#                                 bit 0 = S0 ... bit 7 = S7 (1 << sid); default 0xFF (semua)
#   [11..]   fallback_sequence repeated (mask u8, duration_s u8) pairs
#
# CMD_SET_STREAM payload layout:
#   [0]      stream_id        u8  0..7
#   [1]      color            u8  0x00=RED 0x01=GREEN (auto) / ManualColor for manual
# ---------------------------------------------------------------------------


def build_frame(cmd: int, payload: bytes = b'') -> bytes:
    length = 1 + len(payload)
    return HEADER_BYTES + bytes([length, cmd]) + payload


def pack_conflict_matrix(matrix) -> bytes:
    """Pack an 8x8 conflict matrix into exactly 8 bytes (one bitmask per stream).

    Bit ordering is strictly bit 0 = S0 ... bit 7 = S7 (i.e. ``1 << col``).
    Diagonal self-conflict bits (``matrix[i][i]``) are always cleared so a stream
    never reports a conflict with itself.
    """
    packed = bytearray(8)
    for i in range(8):
        b = 0
        try:
            row = matrix[i]
        except Exception:
            row = []
        for j in range(8):
            if i == j:
                continue  # diagonal always clear
            try:
                if j < len(row) and row[j]:
                    b |= (1 << j)
            except Exception:
                continue
        packed[i] = b & 0xFF
    return bytes(packed)


def encode_init(y_sec: int, r_sec: int, matrix, fallback_sequence=None, enabled_mask: int = 0xFF) -> bytes:
    """Build the CMD_INIT payload (header/len/cmd added by build_frame).

    Layout: [y_sec][r_sec][matrix 8 bytes][enabledMask u8][fallback (mask,dur) pairs...]
    ``fallback_sequence`` entries may use either ``{"mask", "duration_s"}`` or
    ``{"active_streams", "duration_s"}`` (mask derived from active_streams).
    ``enabled_mask`` defaults to 0xFF (all streams enabled).
    """
    payload = bytearray([int(y_sec) & 0xFF, int(r_sec) & 0xFF])
    payload += pack_conflict_matrix(matrix)
    payload.append(int(enabled_mask) & 0xFF)
    if isinstance(fallback_sequence, list):
        for phase in fallback_sequence:
            try:
                if "mask" not in phase and "active_streams" in phase:
                    mask = 0
                    for s in phase.get("active_streams", []):
                        try:
                            mask |= (1 << int(s))
                        except Exception:
                            continue
                    mask &= 0xFF
                else:
                    mask = int(phase.get("mask", 0)) & 0xFF
                dur = int(phase.get("duration_s", 0)) & 0xFF
                payload.append(mask)
                payload.append(dur)
            except Exception:
                continue
    return bytes(payload)


def encode_set_stream(stream_id: int, color: int) -> bytes:
    """Build the CMD_SET_STREAM payload: [stream_id u8, color u8]."""
    return bytes([int(stream_id) & 0xFF, int(color) & 0xFF])


def parse_stream(buffer: bytearray):
    frames = []
    n = len(buffer)
    i = 0
    while i <= n - 5:
        if buffer[i:i+3] == HEADER_BYTES:
            length = buffer[i+3]
            if length == 0:
                i += 1
                continue
            if n >= i + 4 + length:
                cmd = buffer[i+4]
                payload = bytes(buffer[i+5:i+4+length])
                frames.append((cmd, payload))
                i += 4 + length
                continue
        i += 1
    return frames