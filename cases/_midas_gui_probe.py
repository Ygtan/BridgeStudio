# -*- coding: utf-8 -*-
"""临时探针：抓屏 + 枚举 CVLw 顶层窗口（不含任何写操作）。"""
from __future__ import annotations

import sys
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

import win32gui
import win32process
import psutil
from PIL import ImageGrab

OUT = Path(__file__).resolve().parent.parent / "out" / "midas_reference"


def main() -> int:
    stamp = time.strftime("%H%M%S")
    png = OUT / f"gui_probe_{stamp}.png"
    try:
        img = ImageGrab.grab(all_screens=True)
        img.save(png)
        print(f"[shot] {png}  size={img.size}")
    except Exception as exc:  # pragma: no cover
        print(f"[shot] FAILED {exc}")

    rows = []

    def cb(hwnd, _):
        try:
            pid = win32process.GetWindowThreadProcessId(hwnd)[1]
            name = psutil.Process(pid).name().lower()
        except Exception:
            return
        if not name.startswith("cvl"):
            return
        rows.append(
            (
                hwnd,
                win32gui.GetClassName(hwnd),
                win32gui.GetWindowText(hwnd),
                bool(win32gui.IsWindowVisible(hwnd)),
                bool(win32gui.IsWindowEnabled(hwnd)),
                pid,
            )
        )

    win32gui.EnumWindows(cb, None)
    print(f"[win] CVLw 顶层窗口 {len(rows)} 个")
    for hwnd, cls, txt, vis, en, pid in rows:
        print(f"  hwnd={hwnd} pid={pid} cls={cls!r} vis={vis} enabled={en} title={txt!r}")

    modals = [r for r in rows if r[1] == "#32770"]
    print(f"[modal] #32770 对话框 {len(modals)} 个 -> " + ("OK" if not modals else "需清理"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
