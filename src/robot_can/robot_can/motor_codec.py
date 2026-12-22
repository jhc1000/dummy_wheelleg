"""CAN ID/layout helpers for dummy CAN simulation.

This module centralizes the "motor kind + motor id -> CAN IDs/frame layout" mapping
so both dummy_motor_node and robot_can_node use the same rules.

Frame layout (data bytes, little-endian, total 8 bytes each):
- CMD  (control -> motor):
  bytes: 0:cmd(u8) 1-2:pos_cdeg(i16) 3-4:vel_cds(i16) 5-6:eff_dN(i16) 7:reserved(u8)
- STATE(motor -> bridge):
  bytes: 0:status(u8) 1-2:pos_cdeg(i16) 3-4:vel_cds(i16) 5:temp_c(i8, degC) 6:err(u8) 7:online(u8)

All angles are degrees, velocities deg/s.
NOTE: keep total size <= 8 bytes (classic CAN DLC).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Tuple
import struct

# Command codes carried in CMD frame byte0.
CMD_SET = 0x01
CMD_STOP = 0x02
CMD_CALIBRATE = 0x03
CMD_ACTIVATE = 0x04


@dataclass(frozen=True)
class MotorSpec:
    motor_type: str
    motor_id: int
    name: str
    cmd_id: int
    state_id: int


# Base IDs per motor type. Layout is intentionally simple and deterministic.
# wheelleg_joint: 12 joints -> 0x601..0x60C command, 0x701..0x70C state
# ascender: 2 motors -> 0x621..0x622 command, 0x721..0x722 state
# wheel: 4 wheels   -> 0x641..0x644 command, 0x741..0x744 state
_TYPE_BASE: Dict[str, Tuple[int, int, int]] = {
    # type: (cmd_base, state_base, max_count)
    "wheelleg_joint": (0x601, 0x701, 12),
    "ascender": (0x621, 0x721, 4),
    "wheel": (0x641, 0x741, 8),
}


def make_spec(motor_type: str, motor_id: int, name: str) -> MotorSpec:
    if motor_type not in _TYPE_BASE:
        raise ValueError(f"Unknown motor_type '{motor_type}'. Known: {sorted(_TYPE_BASE)}")
    cmd_base, state_base, max_count = _TYPE_BASE[motor_type]
    if motor_id < 0 or motor_id >= max_count:
        raise ValueError(f"motor_id {motor_id} out of range for {motor_type} (0..{max_count - 1})")
    return MotorSpec(
        motor_type=motor_type,
        motor_id=motor_id,
        name=name,
        cmd_id=cmd_base + motor_id,
        state_id=state_base + motor_id,
    )


def encode_command(position: float, velocity: float, effort: float = 0.0, cmd: int = CMD_SET) -> list:
    pos_cdeg = int(max(min(position * 100.0, 32767), -32768))
    vel_cds = int(max(min(velocity * 100.0, 32767), -32768))
    eff_dn = int(max(min(effort * 10.0, 32767), -32768))
    # 8 bytes total: B h h h B
    data = struct.pack('<BhhhB', cmd & 0xFF, pos_cdeg, vel_cds, eff_dn, 0)
    return list(data)


def decode_command(data: bytes) -> Dict[str, float]:
    raw = bytes(data).ljust(8, b'\x00')
    cmd, pos_cdeg, vel_cds, eff_dn, _ = struct.unpack('<BhhhB', raw[:8])
    return {
        "cmd": cmd,
        "position": pos_cdeg / 100.0,
        "velocity": vel_cds / 100.0,
        "effort": eff_dn / 10.0,
    }


def encode_state(position: float, velocity: float, temperature: float, error_code: int, online: bool, status: int = 0) -> list:
    pos_cdeg = int(max(min(position * 100.0, 32767), -32768))
    vel_cds = int(max(min(velocity * 100.0, 32767), -32768))
    temp_c = int(max(min(round(temperature), 127), -128))
    # 8 bytes total: B h h b B B
    data = struct.pack('<BhhbBB', status & 0xFF, pos_cdeg, vel_cds, temp_c, error_code & 0xFF, 1 if online else 0)
    return list(data)


def decode_state(data: bytes) -> Dict[str, float]:
    raw = bytes(data).ljust(8, b'\x00')
    status, pos_cdeg, vel_cds, temp_c, error_code, online = struct.unpack('<BhhbBB', raw[:8])
    return {
        "status": status,
        "position": pos_cdeg / 100.0,
        "velocity": vel_cds / 100.0,
        "temperature": float(temp_c),
        "error_code": int(error_code),
        "online": bool(online),
    }


def spec_from_can_id(can_id: int) -> Tuple[str, int, str]:
    """Return (motor_type, motor_id, frame_kind) for a known CAN ID.

    frame_kind is 'cmd' or 'state'. Raises ValueError for unknown IDs.
    """
    for motor_type, (cmd_base, state_base, max_count) in _TYPE_BASE.items():
        if cmd_base <= can_id < cmd_base + max_count:
            return motor_type, can_id - cmd_base, "cmd"
        if state_base <= can_id < state_base + max_count:
            return motor_type, can_id - state_base, "state"
    raise ValueError(f"Unknown CAN ID: 0x{can_id:X}")
