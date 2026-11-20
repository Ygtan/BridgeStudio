# -*- coding: utf-8 -*-
"""MIDAS Civil GUI 自动化驱动（无 API 授权时的降级路径）。

本机 /API 模式无 socket、带参启动弹"用户名或密码错误"，故只能走 GUI：
  新建项目 -> 文件/导入/MCT 文件 -> 运行分析 -> 结果表格导出文本
用 win32 窗口句柄 + UIA 菜单项定位，避免脆弱的屏幕坐标漂移。

用法::
    python midas_gui_driver.py probe          # 探测当前窗口/菜单状态
    python midas_gui_driver.py new            # 新建项目，处理认证框
    python midas_gui_driver.py import CB01    # 导入指定算例 MCT
"""
from __future__ import annotations

import sys
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

HERE = Path(__file__).resolve().parent
STUDIO = HERE.parent
MCT_DIR = STUDIO / "out" / "midas_cases"

import win32gui  # noqa: E402
import win32con  # noqa: E402
import win32api  # noqa: E402
import win32clipboard as clip  # noqa: E402
import psutil  # noqa: E402
from pywinauto import Desktop  # noqa: E402

MAIN_TITLE_KEY = "Civil 2021"


def log(*a):
    print(*a, flush=True)


def find_main():
    for w in Desktop(backend="uia").windows():
        if MAIN_TITLE_KEY in w.window_text():
            return w
    return None


def cvl_dialogs():
    """列出 CVLw 进程的可见顶层对话框句柄。"""
    out = []

    def cb(h, x):
        try:
            pid = win32process_get_pid(h)
            if psutil.Process(pid).name().lower().startswith("cvl") \
                    and win32gui.IsWindowVisible(h):
                cls = win32gui.GetClassName(h)
                txt = win32gui.GetWindowText(h)
                if cls == "#32770" or txt:
                    x.append((h, txt, cls))
        except Exception:
            pass

    win32gui.EnumWindows(cb, out)
    return out


def win32process_get_pid(h):
    import win32process
    return win32process.GetWindowThreadProcessId(h)[1]


def set_clipboard(text: str):
    clip.OpenClipboard()
    clip.EmptyClipboard()
    clip.SetClipboardText(text)
    clip.CloseClipboard()


def key(vk, mods=(), n=1, delay=0.12):
    for _ in range(n):
        for m in mods:
            win32api.keybd_event(m, 0, 0, 0)
        win32api.keybd_event(vk, 0, 0, 0)
        time.sleep(0.04)
        win32api.keybd_event(vk, 0, win32con.KEYEVENTF_KEYUP, 0)
        for m in reversed(mods):
            win32api.keybd_event(m, 0, win32con.KEYEVENTF_KEYUP, 0)
        time.sleep(delay)


def dismiss_auth():
    """关闭可能出现的 '用户名或密码错误' 对话框，返回是否出现过。"""
    seen = False
    for _ in range(4):
        dlgs = [d for d in cvl_dialogs() if d[2] == "#32770"]
        if not dlgs:
            break
        seen = True
        h, txt, _ = dlgs[0]
        log("  对话框:", txt)
        # 读子控件文字
        kids = []
        win32gui.EnumChildWindows(h, lambda c, x: x.append(
            (c, win32gui.GetClassName(c), win32gui.GetWindowText(c))), kids)
        log("  控件:", [(k[1], k[2]) for k in kids])
        # 点"确定"按钮
        for c, cls, t in kids:
            if cls == "Button" and ("确定" in t or "OK" in t.upper()):
                win32gui.SendMessage(c, win32con.BM_CLICK, 0, 0)
                break
        else:
            win32gui.SendMessage(h, win32con.WM_CLOSE, 0, 0)
        time.sleep(0.5)
    return seen


def menu_click(main, path_texts):
    """按顺序点击 UIA 菜单：先点顶级菜单，再逐层点 MenuItem。"""
    main.set_focus()
    time.sleep(0.3)
    # 找顶级菜单
    top = None
    for c in main.children():
        if c.element_info.control_type == "Menu" and path_texts[0] in c.window_text():
            top = c
            break
    if top is None:
        # 文件菜单固定存在
        for c in main.children():
            if c.element_info.control_type == "Menu":
                top = c
                break
    if top is None:
        log("  找不到顶级菜单")
        return False
    top.click_input()
    time.sleep(0.4)
    # 逐层点击 MenuItem
    for label in path_texts:
        items = main.descendants(control_type="MenuItem")
        match = None
        for it in items:
            t = it.window_text()
            if label in t or t in label:
                match = it
                break
        if match is None:
            log("  找不到菜单项", label,
                "现有:", [it.window_text() for it in items][:30])
            return False
        match.click_input()
        time.sleep(0.5)
    return True


def cmd_probe():
    log("=== probe ===")
    main = find_main()
    log("main:", main.window_text() if main else None)
    log("dialogs:", cvl_dialogs())
    if main:
        menus = [c.window_text() for c in main.children()
                 if c.element_info.control_type == "Menu"]
        log("menus:", menus)
        log("titlebar:", main.window_text())


def cmd_new():
    log("=== new project ===")
    main = find_main()
    if not main:
        log("无 MIDAS 主窗口，请先启动 CVLw.exe")
        return 1
    main.set_focus()
    time.sleep(0.4)
    # 用 Alt+F -> Home -> Enter 新建
    for _ in range(3):
        key(win32con.VK_ESCAPE)
    key(ord("F"), (win32con.VK_MENU,))
    time.sleep(0.5)
    key(win32con.VK_HOME)
    time.sleep(0.2)
    key(win32con.VK_RETURN)
    time.sleep(2.5)
    auth = dismiss_auth()
    log("  认证框出现过:", auth)
    main = find_main()
    log("  now title:", main.window_text() if main else None)
    return 0


def cmd_import(case: str):
    mct = MCT_DIR / case / f"{case.lower()}_*.mct"
    matches = list((MCT_DIR / case).glob("*.mct")) if (MCT_DIR / case).exists() else []
    if not matches:
        log("找不到 MCT:", case, "在", MCT_DIR / case)
        return 1
    mct = matches[0]
    log("=== import ===", mct)
    main = find_main()
    main.set_focus()
    time.sleep(0.4)
    # 文件 -> 导入 -> MIDAS/Civil MCT 文件
    top = None
    for c in main.children():
        if c.element_info.control_type == "Menu":
            top = c
            break
    if not top:
        log("无文件菜单")
        return 1
    top.click_input()
    time.sleep(0.4)
    items = main.descendants(control_type="MenuItem")
    imp = None
    for it in items:
        if it.window_text().startswith("导入"):
            imp = it
            break
    if not imp:
        log("无导入项")
        return 1
    imp.click_input()
    time.sleep(0.6)
    items = main.descendants(control_type="MenuItem")
    mct_item = None
    for it in items:
        if "MCT" in it.window_text().upper():
            mct_item = it
            break
    if not mct_item:
        log("无 MCT 导入项，现有:",
            [it.window_text() for it in items])
        return 1
    log("  MCT 项启用状态:", mct_item.is_enabled())
    mct_item.click_input()
    time.sleep(1.2)
    dismiss_auth()
    # 现在应是文件对话框，粘贴路径
    dlgs = [d for d in cvl_dialogs() if d[2] == "#32770"]
    log("  对话框:", dlgs)
    if not dlgs:
        log("  无文件对话框")
        return 1
    set_clipboard(str(mct))
    key(ord("V"), (win32con.VK_CONTROL,))
    time.sleep(0.5)
    key(win32con.VK_RETURN)
    time.sleep(2.5)
    dismiss_auth()
    log("  after import title:", find_main().window_text())
    return 0


def main(argv):
    if not argv:
        cmd_probe()
        return 0
    cmd = argv[0]
    if cmd == "probe":
        return cmd_probe()
    if cmd == "new":
        return cmd_new()
    if cmd == "import":
        return cmd_import(argv[1] if len(argv) > 1 else "CB01")
    log("未知命令", cmd)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
