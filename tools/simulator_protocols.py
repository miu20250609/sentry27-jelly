"""Frame builders for the desktop simulator. CAN uses little-endian payloads."""
import math
import struct

from referee_simulator import MESSAGES, encode, payloads


NX_BENCH_TX = 0x700
NX_BENCH_RX = 0x701
NX_BENCH_TIMEOUT = 1.0
NX_ANGLES_TX = 0x404


def nx_angles(mode, scan, yaw, pitch):
    """0x404 角度目标载荷：标准数据帧、DLC 5、小端、无帧头或软件 CRC。

    Byte 0: 标志位（bit0 开火，bit1 连续旋转扫描使能）。
    Byte 1-2: target_yaw；Byte 3-4: target_pitch。
    角度均按「度 × 100」四舍五入（半数远离零）后转为 int16。
    """
    flags = int(bool(mode)) | int(bool(scan)) << 1
    try:
        angles = [float(yaw), float(pitch)]
    except (TypeError, ValueError):
        raise ValueError("角度须为数值") from None
    if not all(math.isfinite(v) for v in angles):
        raise ValueError("角度须为有限数值")
    fixed = [int(v * 100 + math.copysign(0.5, v)) for v in angles]
    if not all(-32768 <= v <= 32767 for v in fixed):
        raise ValueError("角度须在 −327.68 至 327.67 度之间")
    return struct.pack("<Bhh", flags, *fixed)


def nx_bench_request(sequence, test_data):
    return struct.pack("<IH", sequence, test_data)


def nx_bench_reply(data):
    if len(data) != 8:
        raise ValueError("NX 回显需要 DLC 8")
    return struct.unpack("<IHH", data)


REF_NAMES = ("比赛状态", "机器人血量", "场地事件", "机器人状态", "功率与热量",
             "增益", "受击事件", "弹量", "RFID", "哨兵信息")
REF_COMMANDS = {f"0x{cmd:04X}  {name}": cmd for (cmd, *_), name in zip(MESSAGES, REF_NAMES)}
MODES = {"正常": "normal", "拆帧": "split", "连续写入": "burst",
         "错误 CRC": "bad-crc", "错误载荷长度": "bad-length"}


def decision(value):
    number = int(value, 0)
    if not 0 <= number <= 0xffffffff:
        raise ValueError("自决策值范围为 0 到 4294967295")
    return struct.pack("<I", number)


def yaw_angle(value):
    try:
        angle = float(value)
    except (TypeError, ValueError):
        raise ValueError("角度须为数值") from None
    if not math.isfinite(angle):
        raise ValueError("角度须为有限数值")
    fixed = int(angle * 100 + math.copysign(0.5, angle))
    if not -32768 <= fixed <= 32767:
        raise ValueError("角度须在 −327.68 至 327.67 度之间")
    return struct.pack("<h", fixed)


def chassis(vx, vy, fold, spin, cap):
    speeds = [float(vx), float(vy)]
    if not all(math.isfinite(v) and -32.768 <= v <= 32.767 for v in speeds):
        raise ValueError("速度须在 −32.768 至 32.767 m/s 之间")
    return struct.pack("<hhB", *(round(v * 1000) for v in speeds),
                       int(spin) | int(fold) << 1 | int(cap) << 2)


def referee_frames(commands, elapsed, robot_id, sequence, mode):
    samples = payloads(elapsed, robot_id)
    return [(cmd, encode(cmd, samples[cmd], sequence + i, mode))
            for i, cmd in enumerate(commands)]


def fold_status(data):
    if len(data) != 1:
        raise ValueError("0x505 应为 DLC 1")
    names = ("禁瞄联锁", "折叠请求有效", "小轴避让到位", "大 pitch 折叠到位", "大 pitch 直立到位")
    return " · ".join(name for i, name in enumerate(names) if data[0] & (1 << i)) or "所有标志为 0"
