"""
上位机启动入口

用法:
  python run_app.py                  → 内置模拟器 (零依赖, 立即验证)
  python run_app.py --tcp            → 连接 TCP 模拟器 (测试真实协议链路)
  python run_app.py --csv data.csv   → CSV 数据回放 (离线分析)
  python run_app.py --serial COM3    → 连接真实 STM32 串口
  python run_app.py --record out.csv → 录制数据到 CSV
"""
import sys
import argparse

sys.path.insert(0, 'E:/AI/projects/data-acquisition-system')

from PyQt5 import QtWidgets, QtGui
from host_app.data_source import BuiltInSimulator, TcpSource, SerialSource, CsvReplaySource
from host_app.main_window import MainWindow


def main():
    parser = argparse.ArgumentParser(description='数据采集与实时可视化上位机')
    parser.add_argument('--tcp', action='store_true', help='连接 TCP 模拟器 127.0.0.1:9999')
    parser.add_argument('--tcp-host', default='127.0.0.1')
    parser.add_argument('--tcp-port', type=int, default=9999)
    parser.add_argument('--csv', help='CSV 文件路径 (数据回放模式)')
    parser.add_argument('--serial', help='串口号 (连接真实 STM32)')
    parser.add_argument('--rate', type=float, default=100.0, help='模拟器/回放 刷新率 Hz')
    parser.add_argument('--profile', default='oval', choices=('oval','figure8','sprint'),
                        help='赛道模式: oval/figure8/sprint')
    parser.add_argument('--record', help='录制数据到 CSV 文件')
    args = parser.parse_args()

    source = None
    if args.csv:
        source = CsvReplaySource(args.csv, args.rate)
    elif args.tcp:
        source = TcpSource(args.tcp_host, args.tcp_port)
    elif args.serial:
        source = SerialSource(args.serial)
    else:
        source = BuiltInSimulator(rate=args.rate, profile=args.profile)

    if not source.open():
        print(f'错误: 无法打开数据源 "{source.name}"')
        sys.exit(1)

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle('Fusion')

    palette = app.palette()
    palette.setColor(palette.Window, QtGui.QColor(13, 13, 26))
    palette.setColor(palette.WindowText, QtGui.QColor(220, 220, 220))
    palette.setColor(palette.Base, QtGui.QColor(20, 20, 35))
    palette.setColor(palette.Text, QtGui.QColor(220, 220, 220))
    palette.setColor(palette.Button, QtGui.QColor(35, 35, 50))
    palette.setColor(palette.ButtonText, QtGui.QColor(220, 220, 220))
    palette.setColor(palette.Highlight, QtGui.QColor(61, 174, 233))
    app.setPalette(palette)

    window = MainWindow(source, record_csv=args.record)
    window.show()

    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
