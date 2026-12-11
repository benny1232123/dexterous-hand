"""Wrist jog console: plug the board in, double-click, hold the arrow keys.

Finds the board by USB VID/PID (0483:5740), so it does not care which COM number
Windows assigned. Shows the same 8-channel telemetry VOFA+ would show, and streams
'L' / 'R' while an arrow key is held; the firmware parks 150 ms after the stream
stops.

VOFA+ must be closed: the CDC port can only be opened by one program.
"""
import ctypes
import ctypes.wintypes as wt
import msvcrt
import struct
import time
import tkinter as tk
import winreg

VID_PID = r"VID_0483&PID_5740"
TAIL = b"\x00\x00\x80\x7f"
FRAME = 36
SEND_MS = 50

BS = chr(92)                     # built here so no layer of escaping can eat it
PORT_PREFIX = BS * 2 + "." + BS  # \\.\  -> device namespace

GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE = ctypes.c_void_p(-1).value

k32 = ctypes.WinDLL("kernel32", use_last_error=True)


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wt.DWORD), ("BaudRate", wt.DWORD),
        ("bits0", wt.DWORD),
        ("wReserved", wt.WORD), ("XonLim", wt.WORD), ("XoffLim", wt.WORD),
        ("ByteSize", wt.BYTE), ("Parity", wt.BYTE), ("StopBits", wt.BYTE),
        ("XonChar", ctypes.c_char), ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char), ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char), ("wReserved1", wt.WORD),
    ]


class TIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wt.DWORD), ("ReadTotalTimeoutMultiplier", wt.DWORD),
        ("ReadTotalTimeoutConstant", wt.DWORD), ("WriteTotalTimeoutMultiplier", wt.DWORD),
        ("WriteTotalTimeoutConstant", wt.DWORD),
    ]


def find_port():
    key_path = r"SYSTEM\CurrentControlSet\Enum\USB" + "\\" + VID_PID
    try:
        root = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key_path)
    except OSError:
        return None
    for i in range(winreg.QueryInfoKey(root)[0]):
        try:
            sub = winreg.OpenKey(root, winreg.EnumKey(root, i) + r"\Device Parameters")
            return winreg.QueryValueEx(sub, "PortName")[0]
        except OSError:
            continue
    return None


class Port:
    """Plain file handle for open/close (CreateFileW refuses these ports here),
    ctypes only for the comm timeouts and the non-blocking read."""

    def __init__(self, name):
        last = None
        device = PORT_PREFIX + name
        for _ in range(4):                      # the CDC re-enumerates after a flash/reset
            try:
                self.f = open(device, "r+b", buffering=0)
                break
            except OSError as exc:
                last = exc
                time.sleep(0.15)
        else:
            raise OSError("打不开 %s：板子没插稳，或 VOFA+ 还占着" % device)
        self.h = msvcrt.get_osfhandle(self.f.fileno())
        to = TIMEOUTS(0xFFFFFFFF, 0, 0, 0, 0)   # read: return whatever is buffered
        k32.SetCommTimeouts(wt.HANDLE(self.h), ctypes.byref(to))

    def write(self, data):
        self.f.write(data)

    def read(self, size=4096):
        buf = ctypes.create_string_buffer(size)
        n = wt.DWORD()
        if not k32.ReadFile(wt.HANDLE(self.h), buf, size, ctypes.byref(n), None):
            return b""
        return buf.raw[:n.value]

    def close(self):
        self.f.close()


k32.CreateFileW.restype = wt.HANDLE
k32.CreateFileW.argtypes = [wt.LPCWSTR, wt.DWORD, wt.DWORD, wt.LPVOID,
                            wt.DWORD, wt.DWORD, wt.HANDLE]
k32.ReadFile.argtypes = [wt.HANDLE, wt.LPVOID, wt.DWORD,
                         ctypes.POINTER(wt.DWORD), wt.LPVOID]
k32.ReadFile.restype = wt.BOOL
k32.WriteFile.argtypes = [wt.HANDLE, wt.LPCVOID, wt.DWORD,
                          ctypes.POINTER(wt.DWORD), wt.LPVOID]
k32.WriteFile.restype = wt.BOOL
k32.GetCommState.argtypes = [wt.HANDLE, ctypes.POINTER(DCB)]
k32.SetCommState.argtypes = [wt.HANDLE, ctypes.POINTER(DCB)]
k32.SetCommTimeouts.argtypes = [wt.HANDLE, ctypes.POINTER(TIMEOUTS)]
k32.CloseHandle.argtypes = [wt.HANDLE]


class App:
    def __init__(self, root):
        self.root = root
        self.port = None
        self.buf = b""
        self.held = 0
        self.tele = [0.0] * 8

        root.title("腕关节点动  ← / →")
        root.geometry("430x300")
        root.configure(bg="#14171c")
        root.bind("<KeyPress-Left>", lambda e: self.press(-1))
        root.bind("<KeyPress-Right>", lambda e: self.press(1))
        root.bind("<KeyRelease-Left>", lambda e: self.release(-1))
        root.bind("<KeyRelease-Right>", lambda e: self.release(1))

        self.status = tk.Label(root, text="未连接", fg="#e06c75", bg="#14171c",
                               font=("Microsoft YaHei", 11))
        self.status.pack(pady=(14, 6))

        row = tk.Frame(root, bg="#14171c")
        row.pack()
        for text, d in (("◀ 反转", -1), ("正转 ▶", 1)):
            b = tk.Button(row, text=text, width=12, height=3, font=("Microsoft YaHei", 12),
                          command=lambda d=d: self.press(d))
            b.pack(side="left", padx=8)
            b.bind("<ButtonRelease-1>", lambda e, d=d: self.release(d))

        self.info = tk.Label(root, text="状态 --   目标 --   角度 --",
                             fg="#9aa4b2", bg="#14171c", font=("Consolas", 12))
        self.info.pack(pady=12)

        self.hint = tk.Label(root, text="按住 ← / → 转动，松开即停\n先关掉 VOFA+，再点“连接”",
                             fg="#5c6370", bg="#14171c", font=("Microsoft YaHei", 9))
        self.hint.pack(side="bottom", pady=8)

        tk.Button(root, text="连接 / 重连", command=self.connect).pack(side="bottom")

        self.connect()
        self.root.after(30, self.poll)

    def connect(self):
        if self.port:
            self.port.close()
            self.port = None
        name = find_port()
        if not name:
            self.status.config(text="没找到板子（VID 0483:5740）", fg="#e06c75")
            return
        try:
            self.port = Port(name)
            self.status.config(text="已连接 " + name, fg="#98c379")
        except OSError as exc:
            self.status.config(text="%s 打不开：%s" % (name, exc), fg="#e06c75")

    def press(self, d):
        self.held = d

    def release(self, d):
        if self.held == d:
            self.held = 0

    def poll(self):
        if self.port:
            try:
                self.buf += self.port.read()
            except OSError:
                self.buf = b""
            while len(self.buf) >= FRAME:
                if self.buf[FRAME - 4:] == TAIL:
                    self.tele = struct.unpack("<8f", self.buf[:FRAME - 4])
                    self.buf = self.buf[FRAME:]
                else:
                    self.buf = self.buf[1:]

        if self.tele[2] != 0.0 or self.tele[0] != 0.0:
            self.info.config(text="状态 %d   目标 %.1f   角度 %.1f" %
                             (int(self.tele[0]), self.tele[1], self.tele[2]))
        self.root.after(30, self.poll)

    def tick(self):
        if self.port and self.held:
            try:
                self.port.write(b"L" if self.held < 0 else b"R")
            except OSError:
                pass
        self.root.after(SEND_MS, self.tick)


if __name__ == "__main__":
    app_root = tk.Tk()
    application = App(app_root)
    app_root.after(SEND_MS, application.tick)
    app_root.mainloop()
