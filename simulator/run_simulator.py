"""
TCP 模拟器入口 — 独立进程运行，通过 TCP 发送二进制协议帧。

用法:
  python run_simulator.py [--port 9999] [--rate 1000] [--mode combined]

连接后模拟器以指定速率生成传感器数据并发送二进制帧。
上位机通过 TCP 连接接收数据，等同于连接真实 STM32。
"""
import sys
import argparse
import socket
import time
import struct

sys.path.insert(0, 'E:/AI/projects/data-acquisition-system')

from shared.protocol import (
    pack_imu, pack_encoder, pack_motor, pack_combined, pack_frame,
    MSG_COMBINED, MSG_IMU, MSG_ENCODER, MSG_MOTOR, MSG_ACK,
    FrameParser,
)
from simulator.sensor_simulator import SensorSimulator, PROFILES


def main():
    parser = argparse.ArgumentParser(description='传感器数据 TCP 模拟器')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9999)
    parser.add_argument('--rate', type=int, default=1000, help='发送频率 Hz')
    parser.add_argument('--profile', default='oval', choices=PROFILES,
                        help='赛道模式: oval(椭圆) / figure8(八字) / sprint(冲刺)')
    parser.add_argument('--mode', default='combined',
                        choices=['combined', 'imu', 'encoder', 'motor', 'all'])
    args = parser.parse_args()

    sim = SensorSimulator(profile=args.profile)
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(1)

    print(f'[模拟器] TCP 服务已启动 -> {args.host}:{args.port}')
    print(f'[模拟器] 赛道: {args.profile} | 频率: {args.rate} Hz | 帧类型: {args.mode}')
    frame_size = 91  # 11(overhead) + 80(payload)
    print(f'[模拟器] 等效带宽: {args.rate * frame_size / 1000:.1f} KB/s (USB-CDC 上限 1500 KB/s)')
    print(f'[模拟器] 等待上位机连接...')

    conn, addr = server.accept()
    print(f'[模拟器] 上位机已连接: {addr[0]}:{addr[1]}')

    frame_parser = FrameParser()
    seq = 0
    interval = 1.0 / args.rate
    last_tick = time.perf_counter()

    conn.sendall(pack_frame(0, 0xFE, b'HELLO'))

    try:
        while True:
            loop_start = time.perf_counter()

            if args.mode == 'combined':
                data = pack_combined(seq, sim.generate_combined())
            elif args.mode == 'imu':
                data = pack_imu(seq, sim.generate_imu())
            elif args.mode == 'encoder':
                data = pack_encoder(seq, sim.generate_encoder())
            elif args.mode == 'motor':
                data = pack_motor(seq, sim.generate_motor())
            elif args.mode == 'all':
                t = seq % 3
                if t == 0:
                    data = pack_imu(seq, sim.generate_imu())
                elif t == 1:
                    data = pack_encoder(seq, sim.generate_encoder())
                else:
                    data = pack_motor(seq, sim.generate_motor())

            try:
                conn.sendall(data)
            except (ConnectionResetError, BrokenPipeError):
                print('[模拟器] 连接断开')
                break

            try:
                conn.setblocking(False)
                raw = conn.recv(4096)
                if raw:
                    frames = frame_parser.feed(raw)
                    for f in frames:
                        if f.msg_type == MSG_ACK and f.crc_ok:
                            pass
                conn.setblocking(True)
            except BlockingIOError:
                conn.setblocking(True)

            seq = (seq + 1) & 0xFFFFFFFF

            elapsed = time.perf_counter() - loop_start
            sleep_time = interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print(f'\n[模拟器] 停止。共发送 {seq} 帧, '
              f'CRC 错误 {frame_parser.error_count}, '
              f'运行时间 {sim.elapsed():.1f}s')
    finally:
        conn.close()
        server.close()


if __name__ == '__main__':
    main()
