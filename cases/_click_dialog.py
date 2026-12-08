# -*- coding: utf-8 -*-
"""按标题 + 按钮文本，对 CVLw 的模态框发送 WM_COMMAND（不模拟键击）。

用法::

    python _click_dialog.py                # 只列出当前模态框
    python _click_dialog.py 是             # 在 CVLw 的框里点文本为「是(&Y)」的按钮
    python _click_dialog.py --id 6         # 点控件 ID 6
    python _click_dialog.py --title CIVILNX 是
"""
from __future__ import annotations

import sys
import time
import warnings

warnings.filterwarnings("ignore")

import win32con
import win32gui
import win32process
import psutil


def cvl_dialogs() -> list[tuple[int, str]]:
    out = []

    def cb(h, _):
        try:
            if win32gui.GetClassName(h) != "#32770":
                return
            pid = win32process.GetWindowThreadProcessId(h)[1]
            if not psutil.Process(pid).name().lower().startswith("cvl"):
                return
            out.append((h, win32gui.GetWindowText(h)))
        except Exception:
            pass

    win32gui.EnumWindows(cb, None)
    return out


def buttons(dlg: int) -> list[tuple[int, int, str]]:
    out = []

    def cb(h, _):
        try:
            if win32gui.GetClassName(h) == "Button":
                out.append((h, win32gui.GetDlgCtrlID(h), win32gui.GetWindowText(h)))
        except Exception:
            pass

    win32gui.EnumChildWindows(dlg, cb, None)
    return out


def main(argv: list[str]) -> int:
    title_filter = None
    want_id = None
    label = None

    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--title" and i + 1 < len(argv):
            title_filter = argv[i + 1]
            i += 2
        elif a == "--id" and i + 1 < len(argv):
            want_id = int(argv[i + 1])
            i += 2
        else:
            label = a
            i += 1

    dialogs = cvl_dialogs()
    print(f"[dialog] CVLw #32770 = {len(dialogs)}")
    for h, t in dialogs:
        print(f"  hwnd={h} title={t!r}")
        for bh, bid, btxt in buttons(h):
            print(f"    btn id={bid} text={btxt!r}")

    if label is None and want_id is None:
        return 0

    for h, t in dialogs:
        if title_filter and title_filter.lower() not in t.lower():
            continue
        for bh, bid, btxt in buttons(h):
            hit = (want_id is not None and bid == want_id) or \
                  (label is not None and label in btxt)
            if hit:
                win32gui.SendMessage(h, win32con.WM_COMMAND, bid, 0)
                print(f"[click] hwnd={h} title={t!r} btn id={bid} {btxt!r}")
                time.sleep(1.2)
                print(f"[click] dialog alive={win32gui.IsWindow(h)}")
                return 0

    print("[click] 未找到匹配按钮")
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
