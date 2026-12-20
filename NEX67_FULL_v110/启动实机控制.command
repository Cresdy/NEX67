#!/bin/zsh
set -eu
cd "${0:A:h}"
echo '第一步只查找 Mac 的 USB 串口。回车开始检测。'
echo '选择编号后才会连接实机。连接前请在设备旁完成通电检查，并释放原串口和蓝牙连接。'
read -r
envdir="$HOME/Library/Caches/NEX67-H5-v001/venv"
if [[ ! -x "$envdir/bin/python" ]]; then
  python3 -m venv "$envdir"
fi
"$envdir/bin/python" -c 'import serial, bleak' 2>/dev/null || "$envdir/bin/python" -m pip install 'pyserial==3.5' 'bleak>=0.22,<2'
"$envdir/bin/python" bridge.py
