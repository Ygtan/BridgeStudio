# -*- coding: utf-8 -*-
"""把 Midas 的「另存为」对话框按 IDOK 关掉，并确认 mcb 落盘。

只用标准控件消息，不注入、不模拟键击。
"""
from __future__ import annotations

import os
import sys
import time
import warnings

warnings.filterwarnings("ignore")

import win32con
import win32gui

TARGET = r"D:\AI-work\BridgeStudio\out\midas_live\nl_cable_stage.mcb"


def find_saveas() -> int:
    hits = []

    def cb(h, _):
        try:
            if win32gui.GetClassName(h) != "#32770":
                return
            if win32gui.GetWindowText(h).strip() != "另存为":
                return
            hits.append(h)
        except Exception:
            pass

    win32gui.EnumWindows(cb, None)
    return hits[0] if hits else 0


def main() -> int:
    dlg = find_saveas()
    if not dlg:
        print("[save] 未找到「另存为」对话框（可能已被处理）")
        print("[save] file exists:", os.path.exists(TARGET))
        return 0

    print(f"[save] dialog hwnd={dlg}")
    # 确认文件名框内容，避免存错地方
    edit = None

    def cbc(h, _):
        nonlocal edit
        try:
            if win32gui.GetClassName(h) == "Edit" and win32gui.GetDlgCtrlID(h) == 1001 \
                    and win32gui.IsWindowVisible(h):
                if edit is None:
                    edit = h
        except Exception:
            pass

    win32gui.EnumChildWindows(dlg, cbc, None)
    if edit:
        print(f"[save] filename edit={edit} text={win32gui.GetWindowText(edit)!r}")

    win32gui.SendMessage(dlg, win32con.WM_COMMAND, 1, 0)  # IDOK
    print("[save] WM_COMMAND IDOK sent")

    for i in range(15):
        time.sleep(1)
        if not win32gui.IsWindow(dlg):
            print(f"[save] dialog closed after {i + 1}s")
            break
        # 可能弹出二次确认
        extra = find_saveas()
        if extra and extra != dlg:
            print(f"[save] 新对话框出现 hwnd={extra} title={win32gui.GetWindowText(extra)!r}")
            break
    else:
        print("[save] dialog 仍在")

    print("[save] file exists:", os.path.exists(TARGET),
          os.path.getsize(TARGET) if os.path.exists(TARGET) else "")
    return 0


if __name__ == "__main__":
    sys.exit(main())
