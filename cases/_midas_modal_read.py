# -*- coding: utf-8 -*-
"""只读：把 CVLw 的 #32770 模态框连同全部子控件文本打印出来。"""
from __future__ import annotations

import sys
import warnings

warnings.filterwarnings("ignore")

import win32gui
import win32process
import psutil

CTRL = {
    "Button": "按钮",
    "Static": "文本",
    "Edit": "输入",
    "ComboBox": "下拉",
    "SysListView32": "列表",
}


def pid_of(hwnd: int) -> tuple[int, str]:
    try:
        pid = win32process.GetWindowThreadProcessId(hwnd)[1]
        return pid, psutil.Process(pid).name().lower()
    except Exception:
        return -1, "?"


def dump(hwnd: int, depth: int = 0) -> None:
    cls = win32gui.GetClassName(hwnd)
    txt = win32gui.GetWindowText(hwnd)
    cid = win32gui.GetDlgCtrlID(hwnd)
    vis = win32gui.IsWindowVisible(hwnd)
    en = win32gui.IsWindowEnabled(hwnd)
    pad = "  " * depth
    label = CTRL.get(cls, cls)
    print(f"{pad}- [{label}] id={cid} vis={int(vis)} en={int(en)} text={txt!r}")
    children = []
    win32gui.EnumChildWindows(hwnd, lambda h, _: children.append(h), None)
    for c in children:
        dump(c, depth + 1)


def main() -> int:
    targets = []

    def cb(hwnd, _):
        pid, name = pid_of(hwnd)
        if name.startswith("cvl") and win32gui.GetClassName(hwnd) == "#32770":
            targets.append(hwnd)

    win32gui.EnumWindows(cb, None)
    print(f"[#32770] {len(targets)} 个")
    for t in targets:
        print("=" * 70)
        main_hwnd = win32gui.GetWindow(t, 4)  # GW_OWNER
        print(f"dialog hwnd={t} owner={main_hwnd} title={win32gui.GetWindowText(t)!r}")
        rect = win32gui.GetWindowRect(t)
        print(f"rect={rect}")
        dump(t)
    return 0


if __name__ == "__main__":
    sys.exit(main())
