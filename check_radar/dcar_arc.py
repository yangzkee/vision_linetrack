#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Dcar 小车控制模块 - 集成 ODOM 惯导反馈
基于 DFLink/V2.0 协议，适用于香橙派等 Linux 设备

功能：
- move/turn 等指令执行完成后，单次访问 ODOM 数据
- 解析并打印当前坐标 (x, y, heading)，供 OpenClaw 读取终端输出

ODOM 数据说明：
- 回传帧直接包含 N_PosX、N_PosY（导航系绝对位置，单位 m）
- 无需用 x/y 速度积分，直接解析即可

依赖: pip install pyserial

用法:
    python dcar_with_odom.py /dev/ttyACM0
    或在脚本中调用 DcarClientWithOdom 的 move/turn 方法

OpenClaw 解析：grep "ODOM_POS:" 或解析 "ODOM_POS:x=1.234,y=0.567,heading=90.0"
"""

import struct
import time
import sys
from typing import Optional, Tuple

try:
    import serial
except ImportError:
    raise ImportError("请安装 pyserial: pip install pyserial")

# ============ 协议常量（与 所有指令帧说明.md 一致）============
FRAME_HEADER = 0xDF
FRAME_TAIL = 0xFD
ROBOT_ID = 0x01
PC_ID = 0x97

# 运动指令
CMD_MOTION_BASE = 0x02
SUB_CMD_VEL_MOTION = 0x67
SUB_CMD_VEL_DISP = 0x64
SUB_CMD_ADAPTIVE_DISP = 0x65
SUB_CMD_ROTATION = 0x66
SUB_CMD_ARC_DISP = 0x63
SUB_CMD_NO_HEAD_LINE = 0x62

# 数据访问
CMD_DATA_ACCESS = 0x04
SUB_CMD_ODOM_DATA1 = 0x80
CMD_DATA_RETURN = 0x6C

# 访问类型
ODOM_ACCESS_SINGLE = 0x02   # 单次访问
ODOM_ACCESS_CONTINUOUS = 0x01  # 持续访问

SCALE_POSITION = 23810  # 原来是10000，实测1米只走了0.42米，修正为10000/0.42≈23810
SCALE_ROTATION = 10000  # 旋转专用缩放因子
SCALE_VELOCITY = 100
SCALE_VELOCITY_SENDVEL = 38  # sendVel 专用：输入 10 对应 10 cm/s（原输入 10 对应 31.25 cm/s，10/31.25≈0.32，100×0.32=32）
SCALE_ANGULAR_SENDVEL = 100  # sendVel 第三参数 V_z：输入 90 对应 90° 旋转（原输入 90 对应 30°，90/30=3，38×3=114）
SCALE_ANGLE = 100
DEFAULT_BAUDRATE = 460800

# ODOM 回传帧：A=0x6C, B=0x80, LEN=0x22(34字节)
ODOM_FRAME_LEN = 43  # 完整帧长度
ODOM_DATA_LEN = 34

# OpenClaw 读取用的输出前缀（便于 grep/解析）
ODOM_OUTPUT_PREFIX = "ODOM_POS:"


def _add_checksum(data: bytearray, data_len: int) -> bytearray:
    """校验和：帧头到帧尾所有字节之和，低16位"""
    checksum_len = data_len + 7
    total = sum(data[i] for i in range(checksum_len))
    data.append(total & 0xFF)
    data.append((total >> 8) & 0xFF)
    return data


def _build_frame_header(cmd_a: int, cmd_b: int) -> bytearray:
    """构建帧头"""
    return bytearray([FRAME_HEADER, ROBOT_ID, PC_ID, cmd_a, cmd_b])


def _send_frame(ser: serial.Serial, frame: bytearray) -> bool:
    """发送帧"""
    try:
        ser.write(frame)
        ser.flush()
        return True
    except Exception:
        return False


# ============ ODOM 单次访问 ============

def request_odom_single(ser: serial.Serial, freq: int = 10) -> bool:
    """
    发送单次 ODOM 访问请求
    访问类型 0x02=单次访问
    """
    frame = _build_frame_header(CMD_DATA_ACCESS, SUB_CMD_ODOM_DATA1)
    frame.append(0x02)
    frame.append(ODOM_ACCESS_SINGLE)
    frame.append(freq & 0xFF)
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 0x02)
    return _send_frame(ser, frame)


def request_odom_continuous(ser: serial.Serial, freq: int = 10) -> bool:
    """
    发送持续 ODOM 访问请求
    访问类型 0x01=持续访问
    """
    frame = _build_frame_header(CMD_DATA_ACCESS, SUB_CMD_ODOM_DATA1)
    frame.append(0x02)
    frame.append(ODOM_ACCESS_CONTINUOUS)
    frame.append(freq & 0xFF)
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 0x02)
    return _send_frame(ser, frame)


def parse_odom_frame(data: bytes) -> Optional[Tuple[float, float, float, float, float]]:
    """
    解析 ODOM 回传帧，提取 N_PosX, N_PosY, Yaw, Vx, Vy
    回传帧格式: DF 97 01 6C 80 22 [34字节数据] FD [校验和]
    数据布局: ACC(6) GYRO(6) Yaw(2) B_Vel(4) N_PosX(4) N_PosY(4) TIME(8)
    """
    if len(data) < 6 + ODOM_DATA_LEN + 3:
        return None
    if data[0] != FRAME_HEADER:
        return None
    if data[1] != PC_ID or data[2] != ROBOT_ID:
        return None
    if data[3] != CMD_DATA_RETURN or data[4] != SUB_CMD_ODOM_DATA1:
        return None
    length = data[5]
    if length != ODOM_DATA_LEN:
        return None
    # 校验帧尾和校验和
    tail_pos = 6 + length
    if tail_pos + 3 > len(data) or data[tail_pos] != FRAME_TAIL:
        return None
    checksum_calc = sum(data[i] for i in range(tail_pos + 1))
    checksum_recv = data[tail_pos + 1] | (data[tail_pos + 2] << 8)
    if checksum_calc != checksum_recv:
        return None
    # 解析数据：偏移 6 开始
    # ACC_X(2) ACC_Y(2) ACC_Z(2) GYRO_X(2) GYRO_Y(2) GYRO_Z(2) = 12
    # Yaw(2) B_VelX(2) B_VelY(2) = 6
    # N_PosX(4) N_PosY(4) = 8
    base = 6
    yaw_raw = struct.unpack_from("<h", data, base + 12)[0]
    heading = float(yaw_raw) / 100.0  # 原始值除以 100 为真实航向角（度）
    vel_x_raw = struct.unpack_from("<h", data, base + 14)[0]
    vel_y_raw = struct.unpack_from("<h", data, base + 16)[0]

    # N_PosX/N_PosY 是 S32 有符号整数
    pos_x_raw = struct.unpack_from("<i", data, base + 18)[0]
    pos_y_raw = struct.unpack_from("<i", data, base + 22)[0]
    
    pos_x = pos_x_raw / SCALE_POSITION
    pos_y = pos_y_raw / SCALE_POSITION
    # 实际速度 = 解算结果 × 0.42（与 SCALE_POSITION 的修正系数一致）
    vx = vel_x_raw / SCALE_VELOCITY * 0.42
    vy = vel_y_raw / SCALE_VELOCITY * 0.42

    return (pos_x, pos_y, heading, vx, vy)


def read_odom_once(ser: serial.Serial, timeout: float = 2.0, retries: int = 2) -> Optional[Tuple[float, float, float, float, float]]:
    """
    持续访问 ODOM，等待并解析回传帧
    解析成功后发送单次访问请求停止持续访问
    返回 (pos_x, pos_y, heading, vx, vy) 或 None
    """
    for attempt in range(retries):
        ser.reset_input_buffer()
        # 先发送持续访问请求
        if not request_odom_continuous(ser):
            continue
        
        # 等待一段时间让数据更新
        time.sleep(0.5)
        
        # 发送单次访问请求停止持续访问
        request_odom_single(ser)
        
        # 然后读取回传的数据
        deadline = time.time() + timeout
        buf = bytearray()
        while time.time() < deadline:
            if ser.in_waiting > 0:
                buf.extend(ser.read(ser.in_waiting))
            for i in range(len(buf) - ODOM_FRAME_LEN + 1):
                if buf[i] == FRAME_HEADER and buf[i + 3] == CMD_DATA_RETURN and buf[i + 4] == SUB_CMD_ODOM_DATA1:
                    frame = bytes(buf[i : i + ODOM_FRAME_LEN])
                    result = parse_odom_frame(frame)
                    if result is not None:
                        return result
            time.sleep(0.01)
        if attempt < retries - 1:
            time.sleep(0.2)
    return None


def print_odom_for_openclaw(pos_x: float, pos_y: float, heading: float) -> None:
    """
    按固定格式打印坐标，供 OpenClaw 解析
    格式: ODOM_POS:x=1.234,y=0.567,heading=90.0
    """
    print(f"{ODOM_OUTPUT_PREFIX}x={pos_x:.4f},y={pos_y:.4f},heading={heading:.2f}", flush=True)


# ============ 运动指令（带完成等待）============

# 所有指令的完成帧格式: DF 97 01 6F [cmd_b] 02 [状态进度U8] [提示信息U8] FD [校验和]
# 中间两字节为 FF FF 时表示轨迹完成
MOTION_DONE_FRAME_LEN = 11  # 6(头) + 2(数据) + 1(FD) + 2(校验)


def _wait_motion_done(ser: serial.Serial, timeout: float = 30.0) -> bool:
    """等待运动完成回传帧，仅当 状态进度=0xFF 且 提示信息=0xFF 时判定为轨迹完成"""
    deadline = time.time() + timeout
    buf = bytearray()
    while time.time() < deadline:
        if ser.in_waiting > 0:
            buf.extend(ser.read(ser.in_waiting))
        for i in range(len(buf) - MOTION_DONE_FRAME_LEN + 1):
            # DF 97 01 6F [cmd_b] 02 [状态进度] [提示信息] FD，FF FF 表示完成
            if (
                buf[i] == FRAME_HEADER
                and buf[i + 1] == PC_ID
                and buf[i + 2] == ROBOT_ID
                and buf[i + 3] == 0x6F
                and buf[i + 5] == 0x02
                and buf[i + 6] == 0xFF  # 状态进度
                and buf[i + 7] == 0xFF  # 提示信息
                and buf[i + 8] == FRAME_TAIL
            ):
                return True
        time.sleep(0.01)
    return False


def sendpos(ser: serial.Serial, p_x: float, p_y: float, p_z: float, max_spd: float) -> bool:
    """自适应位移"""
    if max_spd <= 0 or max_spd > 100:
        return False
    posx = int(p_x * SCALE_POSITION)
    posy = int(p_y * SCALE_POSITION)
    posz = int(p_z * SCALE_POSITION)
    spd = int(max_spd * SCALE_VELOCITY)
    frame = _build_frame_header(CMD_MOTION_BASE, SUB_CMD_ADAPTIVE_DISP)
    frame.append(14)
    frame.extend(struct.pack("<i", posx))
    frame.extend(struct.pack("<i", posy))
    frame.extend(struct.pack("<i", posz))
    frame.extend(struct.pack("<h", spd))
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 14)
    return _send_frame(ser, frame)


def sendVelDisplacement(ser: serial.Serial, V_x: float, V_y: float, V_z: float, r_max: float) -> bool:
    """匀速位移"""
    if r_max <= 0 or r_max > 100:
        return False
    vx = int(V_x * SCALE_POSITION)
    vy = int(V_y * SCALE_POSITION)
    vz = int(V_z * SCALE_POSITION)
    spd = int(r_max * SCALE_VELOCITY)
    frame = _build_frame_header(CMD_MOTION_BASE, SUB_CMD_VEL_DISP)
    frame.append(0x0E)
    frame.extend(struct.pack("<i", vx))
    frame.extend(struct.pack("<i", vy))
    frame.extend(struct.pack("<i", vz))
    frame.extend(struct.pack("<h", spd))
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 0x0E)
    return _send_frame(ser, frame)


def sendrot(ser: serial.Serial, r_x: float, r_y: float, r_z: float, r_max: float) -> bool:
    """旋转"""
    if r_max <= 0 or r_max > 100:
        return False
    rotx = int(r_x * SCALE_ANGLE)
    roty = int(r_y * SCALE_ANGLE)
    rotz = int(r_z * SCALE_ROTATION)
    rotspd = int(r_max * SCALE_VELOCITY)
    frame = _build_frame_header(CMD_MOTION_BASE, SUB_CMD_ROTATION)
    frame.append(0x0A)
    frame.extend(struct.pack("<h", rotx))
    frame.extend(struct.pack("<h", roty))
    frame.extend(struct.pack("<i", rotz))
    frame.extend(struct.pack("<h", rotspd))
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 0x0A)
    return _send_frame(ser, frame)


def sendVel(ser: serial.Serial, V_x: float, V_y: float, V_z: float) -> bool:
    """匀速运动，V_x/V_y 单位 cm/s，V_z 单位度（先旋转角度再向对应方向移动），例如 V_z=90 表示旋转 90°"""
    vx = int(V_x * SCALE_VELOCITY_SENDVEL)
    vy = int(V_y * SCALE_VELOCITY_SENDVEL)
    vz = int(V_z * SCALE_ANGULAR_SENDVEL)
    frame = _build_frame_header(CMD_MOTION_BASE, SUB_CMD_VEL_MOTION)
    frame.append(0x06)
    frame.extend(struct.pack("<h", vx))
    frame.extend(struct.pack("<h", vy))
    frame.extend(struct.pack("<h", vz))
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 0x06)
    return _send_frame(ser, frame)


def stop(ser: serial.Serial) -> bool:
    """停止"""
    return sendVel(ser, 0.0, 0.0, 0.0)


def sendArcDisplacement(ser: serial.Serial, radius: float, angle: float, speed: float) -> bool:
    """
    圆弧轨迹指令
    帧格式：DF 01 97 02 63 06 [radius×100] [angle×100] [speed×100] FD [校验和]
    radius: 半径(m)，S16，×100
    angle: 角度(°)，S16，×100，正=左转，负=右转
    speed: 速度(m/s)，S16，×100，负=后退
    """
    radius_raw = int(radius * SCALE_ANGLE)
    angle_raw = int(angle * SCALE_ANGLE)
    speed_raw = int(speed * SCALE_VELOCITY)
    frame = _build_frame_header(CMD_MOTION_BASE, SUB_CMD_ARC_DISP)
    frame.append(0x06)
    frame.extend(struct.pack("<h", radius_raw))
    frame.extend(struct.pack("<h", angle_raw))
    frame.extend(struct.pack("<h", speed_raw))
    frame.append(FRAME_TAIL)
    _add_checksum(frame, 0x06)
    return _send_frame(ser, frame)


# ============ 带 ODOM 反馈的客户端 ============

class DcarClientWithOdom:
    """
    小车控制客户端，集成 ODOM 惯导反馈
    每次 move/turn 执行完成后，自动单次访问 ODOM 并打印坐标
    OpenClaw 可解析终端输出的 ODOM_POS: 行获取位置
    """

    def __init__(self, port: str = "/dev/ttyACM0", baudrate: int = DEFAULT_BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self._ser: Optional[serial.Serial] = None

    def open(self) -> bool:
        try:
            self._ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            return True
        except Exception:
            return False

    def close(self):
        if self._ser and self._ser.is_open:
            self._ser.close()
        self._ser = None

    def __enter__(self):
        if not self.open():
            raise RuntimeError(f"无法打开串口 {self.port}")
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    @property
    def ser(self) -> serial.Serial:
        if self._ser is None or not self._ser.is_open:
            raise RuntimeError("串口未打开")
        return self._ser

    def _exec_and_report_odom(
        self,
        send_fn,
        *args,
        motion_timeout: float = 30.0,
    ) -> bool:
        """执行指令，等待回传帧 FF FF 表示轨迹完成后，再读取 ODOM 并打印。"""
        self.ser.reset_input_buffer()
        if not send_fn(self.ser, *args):
            return False
        motion_ok = _wait_motion_done(self.ser, motion_timeout)
        if not motion_ok:
            self.ser.reset_input_buffer()
            time.sleep(0.3)
        else:
            time.sleep(0.1)
        odom = read_odom_once(self.ser)
        if odom is not None:
            print_odom_for_openclaw(odom[0], odom[1], odom[2])
        else:
            err = "motion_timeout" if not motion_ok else "odom_read_failed"
            print(f"ODOM_POS:ERROR={err}", flush=True)
        return odom is not None

    def move(self, p_x: float, p_y: float, p_z: float = 0.0, max_spd: float = 10.0) -> bool:
        """自适应位移，执行完后打印 ODOM 坐标"""
        return self._exec_and_report_odom(sendpos, p_x, p_y, p_z, max_spd)

    def move_vel(self, V_x: float, V_y: float, V_z: float = 0.0, r_max: float = 10.0) -> bool:
        """匀速位移，执行完后打印 ODOM 坐标"""
        return self._exec_and_report_odom(sendVelDisplacement, V_x, V_y, V_z, r_max)

    def turn(self, r_z: float, r_max: float = 20.0) -> bool:
        """绕 Z 轴旋转，执行完后打印 ODOM 坐标"""
        return self._exec_and_report_odom(sendrot, 0.0, 0.0, r_z, r_max)

    def arc(self, radius: float, angle: float, speed: float = 2.0) -> bool:
        """圆弧轨迹，执行完后打印 ODOM 坐标。radius(m), angle(°), speed(m/s)。
        等待回传帧状态进度=FF、提示信息=FF 表示轨迹完成后，再读取 ODOM。"""
        return self._exec_and_report_odom(sendArcDisplacement, radius, angle, speed)

    def get_odom(self) -> Optional[Tuple[float, float, float, float, float]]:
        """单次读取 ODOM，不执行运动"""
        return read_odom_once(self.ser)

    def sendVel(self, V_x: float, V_y: float, V_z: float) -> bool:
        """匀速运动（不等待完成，不打印 ODOM）"""
        return sendVel(self.ser, V_x, V_y, V_z)

    def stop(self) -> bool:
        return stop(self.ser)


# ============ 命令行入口 ============

if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"

    try:
        with DcarClientWithOdom(port) as client:
            ser = client.ser
            
            # 等待小车主控复位完成（解决 Python 打开串口导致复位的问题）
            print("正在连接小车...", flush=True)
            time.sleep(2.0)
            
            print(f"--- 任务启动：以 0.5m/s 前进 6 秒，实时监控 ODOM ---", flush=True)

            # 1. 开启持续访问模式 (频率 20Hz)
            request_odom_continuous(ser, freq=20)
            time.sleep(0.1) # 给底层一点处理时间
            
            # 2. 发送前进指令 (Vx=0.5)
            client.sendVel(0.0, 0.0, 180.0)
            
            start_time = time.time()
            buf = bytearray()
            
            # 3. 循环 6 秒读取并解析
            while time.time() - start_time < 6.0:
                if ser.in_waiting > 0:
                    buf.extend(ser.read(ser.in_waiting))
                
                # 寻找并解析 ODOM 完整帧
                while len(buf) >= ODOM_FRAME_LEN:
                    header_idx = buf.find(FRAME_HEADER)
                    if header_idx == -1:
                        buf.clear()
                        break
                    if header_idx > 0:
                        del buf[:header_idx]
                        if len(buf) < ODOM_FRAME_LEN: break
                    
                    if buf[3] == CMD_DATA_RETURN and buf[4] == SUB_CMD_ODOM_DATA1:
                        frame = bytes(buf[:ODOM_FRAME_LEN])
                        res = parse_odom_frame(frame)
                        if res:
                            x, y, yaw, vx, vy = res
                            # 自然语言打印
                            print(f"小车当前坐标为 ({x:6.3f}m, {y:6.3f}m)，"
                                  f"线速度 Vx={vx:5.2f}m/s, Vy={vy:5.2f}m/s，"
                                  f"航向角为 {yaw:6.1f}°", flush=True)
                        del buf[:ODOM_FRAME_LEN]
                    else:
                        del buf[0]
                
                time.sleep(0.01)

            # 4. 任务结束，停止小车并关闭持续推送
            client.stop()
            request_odom_single(ser) 
            print("--- 任务完成：小车已停止 ---", flush=True)

    except Exception as e:
        print(f"执行出错: {e}", flush=True)
        sys.exit(1)
