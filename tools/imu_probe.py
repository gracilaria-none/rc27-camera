#!/usr/bin/env python3
"""探测串口 IMU：扫描波特率并识别常见协议帧头。

用法：
    python3 tools/imu_probe.py [/dev/ttyUSB0]
"""

import argparse
import sys
import time

import serial

BAUDS = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600,
         1000000, 1500000, 2000000]

# WIT(维特智能) 11 字节帧：0x55 + 类型 + 8 字节数据 + 1 字节校验
# 校验 = 前 10 字节求和取低 8 位
WIT_TYPES = {0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
             0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F, 0x60, 0x61, 0x62, 0x63,
             0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x6B, 0x71, 0x72}


def count_wit(buf):
    """返回 (合法帧数, 类型集合)。"""
    n, kinds, i = 0, set(), 0
    while i + 11 <= len(buf):
        if (buf[i] == 0x55
                and buf[i + 1] in WIT_TYPES
                and (sum(buf[i:i + 10]) & 0xFF) == buf[i + 10]):
            n += 1
            kinds.add(buf[i + 1])
            i += 11
        else:
            i += 1
    return n, kinds


def count_pair(buf, a, b):
    """统计连续出现在合理间隔上的双字节帧头次数。"""
    n, i = 0, 0
    while i + 1 < len(buf):
        if buf[i] == a and buf[i + 1] == b:
            n += 1
            i += 2
        else:
            i += 1
    return n


def ascii_preview(buf):
    out = []
    for c in buf:
        if 32 <= c < 127:
            out.append(chr(c))
        elif c in (0x0A, 0x0D):
            out.append('\n')
        else:
            out.append('.')
    return ''.join(out)


def probe_port(port, duration=1.2):
    results = []
    for baud in BAUDS:
        try:
            ser = serial.Serial(port, baud, timeout=0.05)
        except (serial.SerialException, OSError) as e:
            print(f'[!] 打开 {port} @ {baud} 失败: {e}')
            return None
        try:
            ser.reset_input_buffer()
            t0 = time.time()
            chunks = []
            while time.time() - t0 < duration:
                chunk = ser.read(256)
                if chunk:
                    chunks.append(chunk)
            buf = b''.join(chunks)
        finally:
            ser.close()

        wit_n, wit_kinds = count_wit(buf)
        sigs = {
            'WIT(0x55,校验合法)': wit_n,
            'FDILink(0xFC)': buf.count(0xFC),
            'Hipnuc(0x5A 0xA5)': count_pair(buf, 0x5A, 0xA5),
            'Yesense(0x59 0x53)': count_pair(buf, 0x59, 0x53),
        }
        best_sig = max(sigs, key=sigs.get)
        score = sigs[best_sig]
        results.append((score, baud, len(buf), best_sig, sigs, buf))
        if buf:
            print(f'--- {baud} baud: {len(buf)} 字节, 最佳候选 {best_sig} x{score}')
            print('    HEX  :', buf[:48].hex(' '))
            print('    ASCII:', repr(ascii_preview(buf[:48])))
        else:
            print(f'--- {baud} baud: 无数据')

    results.sort(key=lambda r: r[0], reverse=True)
    top = results[0]
    print()
    print('=' * 60)
    print(f'最可能的波特率: {top[1]}  (候选 {top[3]} x{top[0]}, {top[2]} 字节)')
    print('各波特率得分:')
    for score, baud, n, best_sig, sigs, _ in results:
        if n:
            detail = ', '.join(f'{k}={v}' for k, v in sigs.items() if v)
            print(f'  {baud:>8}: {score:>4}  {detail}')
    return top[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', nargs='?', default='/dev/ttyUSB0')
    ap.add_argument('--duration', type=float, default=1.2)
    args = ap.parse_args()
    try:
        probe_port(args.port, args.duration)
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == '__main__':
    main()
