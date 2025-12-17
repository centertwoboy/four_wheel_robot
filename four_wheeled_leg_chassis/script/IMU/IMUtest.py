#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import sys
import os
import serial
import serial.tools.list_ports
import threading
import struct
import time
import platform
import transforms3d as tfs  # pip install transforms3d -i https://pypi.tuna.tsinghua.edu.cn/simple
from serial import EIGHTBITS, PARITY_NONE, STOPBITS_ONE

# ---------------- 宏定义参数 ----------------
PI = 3.141592653589793
DEG_TO_RAD = 0.017453292519943295
FRAME_HEAD = 'fc'
FRAME_END = 'fd'
TYPE_IMU = '40'
TYPE_AHRS = '41'
TYPE_INSGPS = '42'
TYPE_GEODETIC_POS = '5c'
TYPE_GROUND = 'f0'
TYPE_SYS_STATE = '50'
TYPE_BODY_ACCELERATION = '62'
TYPE_ACCELERATION = '61'
TYPE_MSG_BODY_VEL = '60'
IMU_LEN = '38'  # 56 bytes
AHRS_LEN = '30'  # 48 bytes
INSGPS_LEN = '48'  # 72 bytes
GEODETIC_POS_LEN = '20'  # 32 bytes
SYS_STATE_LEN = '64'  # 100 bytes
BODY_ACCELERATION_LEN = '10'  # 16 bytes
ACCELERATION_LEN = '0c'  # 12 bytes

isrun = True

# ---------------- 获取命令行输入参数 ----------------
def parse_opt(known=False):
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=str, default='COM8',
                        help='the models serial port receive data; example: Windows: COM3, Linux: /dev/ttyUSB0')
    parser.add_argument('--bps', type=int, default=921600, help='the models baud rate set; default: 921600')
    parser.add_argument('--timeout', type=int, default=20, help='set the serial port timeout; default: 20')
    receive_params = parser.parse_known_args()[0] if known else parser.parse_args()
    return receive_params

# ---------------- 寻找串口 ----------------
def find_serial():
    port_list = list(serial.tools.list_ports.comports())
    for port in port_list:
        if os.path.realpath(opt.port) == os.path.realpath(port.device):
            return True
    return False

def open_port():
    if find_serial():
        print("find this port : " + opt.port)
    else:
        print("error:  unable to find this port : " + opt.port)
        exit(1)

# ---------------- 平台检测 ----------------
def UsePlatform():
    sys_str = platform.system()
    if sys_str == "Windows":
        print("Call Windows tasks")
    elif sys_str == "Linux":
        print("Call Linux tasks")
    else:
        print("Other System tasks: %s" % sys_str)
    return sys_str

# ---------------- 接收数据线程 ----------------
def receive_data():
    open_port()
    try:
        serial_ = serial.Serial(port=opt.port, baudrate=opt.bps, bytesize=EIGHTBITS, parity=PARITY_NONE,
                                stopbits=STOPBITS_ONE, timeout=opt.timeout)
        print("baud rates = " + str(serial_.baudrate))
    except:
        print("error:  unable to open port .")
        exit(1)

    while serial_.isOpen() and tr.is_alive():
        if not threading.main_thread().is_alive():
            print('done')
            break
        check_head = serial_.read().hex()
        if check_head != FRAME_HEAD:
            continue
        head_type = serial_.read().hex()
        if head_type not in [TYPE_IMU, TYPE_AHRS, TYPE_INSGPS, TYPE_GEODETIC_POS,
                             TYPE_GROUND, TYPE_SYS_STATE, TYPE_MSG_BODY_VEL,
                             TYPE_BODY_ACCELERATION, TYPE_ACCELERATION]:
            continue
        check_len = serial_.read().hex()
        # 校验长度
        if head_type == TYPE_IMU and check_len != IMU_LEN:
            continue
        elif head_type == TYPE_AHRS and check_len != AHRS_LEN:
            continue
        elif head_type == TYPE_INSGPS and check_len != INSGPS_LEN:
            continue
        elif head_type == TYPE_GEODETIC_POS and check_len != GEODETIC_POS_LEN:
            continue
        elif head_type == TYPE_SYS_STATE and check_len != SYS_STATE_LEN:
            continue
        elif head_type == TYPE_MSG_BODY_VEL and check_len != ACCELERATION_LEN:
            continue
        elif head_type == TYPE_BODY_ACCELERATION and check_len != BODY_ACCELERATION_LEN:
            continue
        elif head_type == TYPE_ACCELERATION and check_len != ACCELERATION_LEN:
            continue

        _ = serial_.read(1)  # SN
        _ = serial_.read(1)  # CRC8
        _ = serial_.read(2)  # CRC16

        # ---------------- 解析 IMU 数据 ----------------
        if head_type == TYPE_IMU:
            data_s = serial_.read(int(IMU_LEN, 16))
            IMU_DATA = struct.unpack('12f ii', data_s[0:56])
            # 角速度
            gyro_x, gyro_y, gyro_z = IMU_DATA[0:3]
            # 加速度
            acc_x, acc_y, acc_z = IMU_DATA[3:6]
            print(f"Gyro -> X: {gyro_x:.3f} rad/s, Y: {gyro_y:.3f} rad/s, Z: {gyro_z:.3f} rad/s")
            print(f"Acc  -> X: {acc_x:.3f} m/s², Y: {acc_y:.3f} m/s², Z: {acc_z:.3f} m/s²")

        # ---------------- 解析 AHRS 数据 ----------------
        elif head_type == TYPE_AHRS:
            data_s = serial_.read(int(AHRS_LEN, 16))
            AHRS_DATA = struct.unpack('10f ii', data_s[0:48])
            roll, pitch, heading = AHRS_DATA[3:6]
            print(f"AHRS -> Roll: {roll:.3f}, Pitch: {pitch:.3f}, Heading: {heading:.3f}")

        # ---------------- 解析 INSGPS 数据 ----------------
        elif head_type == TYPE_INSGPS:
            data_s = serial_.read(int(INSGPS_LEN, 16))
            INSGPS_DATA = struct.unpack('16f ii', data_s[0:72])
            vel_x, vel_y, vel_z = INSGPS_DATA[0:3]
            print(f"INS Velocity -> X: {vel_x:.3f}, Y: {vel_y:.3f}, Z: {vel_z:.3f}")

        # ---------------- 解析 GPS 数据 ----------------
        elif head_type == TYPE_GEODETIC_POS:
            data_s = serial_.read(int(GEODETIC_POS_LEN, 16))
            latitude = struct.unpack('d', data_s[0:8])[0]
            longitude = struct.unpack('d', data_s[8:16])[0]
            height = struct.unpack('d', data_s[16:24])[0]
            print(f"GPS -> Lat: {latitude:.6f}, Lon: {longitude:.6f}, H: {height:.3f}")

        # 其他数据类型不打印，可根据需要添加
        else:
            _ = serial_.read(int(check_len, 16))


# ---------------- 主程序 ----------------
if __name__ == "__main__":
    print(UsePlatform())
    opt = parse_opt()
    tr = threading.Thread(target=receive_data)
    tr.start()
    while True:
        try:
            if tr.is_alive():
                time.sleep(1)
            else:
                break
        except (KeyboardInterrupt, SystemExit):
            print("Exit program")
            break
