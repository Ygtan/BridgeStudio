"""探针：列出当前 Midas 窗口与菜单项，供 GUI 驱动适配新版标题。

背景
----
`cases/midas_gui_driver.py` 把主窗口标题硬编码为 ``"Civil 2021"``，但本机装的是
新版（标题栏为 ``midas Civil``）。且它假定文件对话框是旧式 ``#32770``，
新版 NX 可能是通用对话框。这个探针只读窗口结构，不点击任何东西。

用处：把得到的真实标题关键字与菜单项文字回填进驱动，并在 skill 里记下
"版本不同 → 标题关键字要重新 probe"这条。
"""
from __future__ import annotations
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import win32gui  # noqa: E402
import psutil  # noqa: E402
from pywinauto import Desktop  # noqa: E402


def main() -> int:
    print("=== 可见顶层窗口（标题含 midas / civil / CVL，不分大小写）===")
    hits = []
    for w in Desktop(backend="uia").windows():
        try:
            t = w.window_text()
        except Exception:                        # noqa: BLE001
            continue
        if any(k in t.lower() for k in ("midas", "civil", "cvl")):
            proc = ""
            try:
                proc = psutil.Process(w.process_id()).name()
            except Exception:                    # noqa: BLE001
                pass
            print(f"  title={t!r}  pid={w.process_id()} proc={proc}")
            hits.append(w)

    print("\n=== 进程 CVLw / MidasCivil ===")
    for p in psutil.process_iter(["name", "pid"]):
        n = (p.info.get("name") or "").lower()
        if "cvl" in n or "midas" in n:
            print(f"  {p.info['name']}  pid={p.info['pid']}")

    if not hits:
        print("\n[!] 没找到 Midas 窗口：可能最小化/被其他窗口挡住，或进程名不同")
        return 1

    main_w = hits[0]
    print(f"\n=== 主窗口 {main_w.window_text()!r} 的 Menu ===")
    try:
        for c in main_w.children():
            if c.element_info.control_type == "Menu":
                print(f"  菜单: {c.window_text()!r}")
    except Exception as e:                       # noqa: BLE001
        print("  读取失败:", str(e)[:80])

    print("\n=== 前 25 个 MenuItem（用于核对'导入'与'MCT'文字）===")
    try:
        items = main_w.descendants(control_type="MenuItem")
        for it in items[:25]:
            try:
                print(f"  {it.window_text()!r} enabled={it.is_enabled()}")
            except Exception:                    # noqa: BLE001
                pass
        print(f"  合计 {len(items)} 个 MenuItem")
    except Exception as e:                       # noqa: BLE001
        print("  读取失败:", str(e)[:80])

    print("\n=== 顶层对话框（类名）===")
    out = []

    def cb(hwnd, _):
        if not win32gui.IsWindowVisible(hwnd):
            return
        t = win32gui.GetWindowText(hwnd)
        if not t:
            return
        _, pid = win32gui.GetWindowThreadProcessId(hwnd)
        try:
            pname = psutil.Process(pid).name()
        except Exception:                        # noqa: BLE001
            pname = ""
        if "cvl" in pname.lower() or "midas" in pname.lower():
            out.append((hwnd, win32gui.GetClassName(hwnd), t))

    win32gui.EnumWindows(cb, None)
    for hwnd, cls, t in out:
        print(f"  hwnd={hwnd} class={cls!r} title={t!r}")
    if not out:
        print("  （无）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
