"""Emergency jog over the board's USB CDC port.

Hold the left / right arrow key to rotate the wrist. The firmware advances the
target at 25 deg/s while 'L' / 'R' bytes keep arriving and parks in place 150 ms
after they stop, so a pulled cable or a crashed script cannot keep the motor
moving.

VOFA+ must be closed first: the CDC port can only be opened by one program.

Usage: python tools/jog_control.py [COM7]
"""
import ctypes
import sys
import time

VK_LEFT = 0x25
VK_RIGHT = 0x27
SEND_PERIOD_S = 0.05


def held(vk):
    return bool(ctypes.windll.user32.GetAsyncKeyState(vk) & 0x8000)


def open_port(name):
    try:
        import serial  # pyserial, when installed
        return serial.Serial(name, 115200, timeout=0)
    except ImportError:
        pass
    # USB CDC ignores the baud rate, so a plain handle works without any package
    return open("\\\\.\\" + name, "wb", buffering=0)


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "COM7"
    try:
        port = open_port(name)
    except OSError as exc:
        sys.exit("打不开 %s: %s\n先关掉 VOFA+，再确认端口号" % (name, exc))

    print("%s 已打开：按住 ← / → 转动，Ctrl+C 退出" % name)
    try:
        while True:
            if held(VK_LEFT):
                port.write(b"L")
            elif held(VK_RIGHT):
                port.write(b"R")
            time.sleep(SEND_PERIOD_S)
    except KeyboardInterrupt:
        print("\n已退出；150 ms 内电机自动停在原地")


if __name__ == "__main__":
    main()
