#!/usr/bin/env python3
"""固定基座实机巡检入口，Link6 使用连续角度选点。"""
import sys

from inspection_pkg.hardware_auto_inspection_v2 import main as inspection_main


def main(argv=None):
    return inspection_main(argv, discrete_wrist=False)


if __name__ == '__main__':
    sys.exit(main())
