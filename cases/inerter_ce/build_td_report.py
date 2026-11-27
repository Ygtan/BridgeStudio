"""把时程对拍结果组装成自包含 HTML 报告（内嵌 SVG 曲线 + 误差表）。

不依赖任何 CDN / JS 库：曲线与误差图在 Python 侧生成 SVG 直接嵌入 HTML，
离线预览、本地文件打开均可正常显示。
"""
from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
TD = HERE / "timehistory"
REPORT = HERE / "inerter_timehistory_report.html"


def load_curves() -> dict:
    """四方式按共同时刻抽样（每 4 点），降低报告体积。"""
    import sys
    sys.path.insert(0, str(HERE))
    from compare_td import read_fem, read_ansys, TD as TD_DIR
    series = {
        "FEM PORT（原生 INERTER）": read_fem(TD_DIR / "td_fem_port_a4.csv"),
        "FEM MASS（等效质量）": read_fem(TD_DIR / "td_fem_mass_a4.csv"),
        "ANSYS CE（质量放大）": read_ansys(TD_DIR / "td_ce_a4.csv"),
        "ANSYS EQMASS（等效质量）": read_ansys(TD_DIR / "td_eqmass.csv"),
    }
    maps = [{round(t, 6): u for t, u in r} for r in series.values()]
    common = sorted(set.intersection(*[set(m) for m in maps]))
    out = {}
    for name, mp in zip(series, maps):
        out[name] = [[t, round(mp[t], 9)] for i, t in enumerate(common) if i % 4 == 0]
    return out


def _frame(width: int, height: int, left: int, right: int, top: int, bottom: int,
           xmin: float, xmax: float, ymin: float, ymax: float, ylabel: str) -> tuple[list[str], callable, callable]:
    """生成 SVG 背景/坐标轴/网格，返回文字片段和坐标映射函数。"""
    pw, ph = width - left - right, height - top - bottom
    X = lambda t: left + (t - xmin) / (xmax - xmin) * pw
    Y = lambda u: top + ph - (u - ymin) / (ymax - ymin) * ph
    p: list[str] = [
        f'<rect x="0" y="0" width="{width}" height="{height}" fill="#ffffff"/>',
        f'<rect x="{left}" y="{top}" width="{pw}" height="{ph}" fill="#fbfcfd" stroke="#d8dee4"/>',
    ]
    # 横向网格与刻度
    for i in range(5):
        v = ymin + (ymax - ymin) * i / 4
        y = Y(v)
        p.append(f'<line x1="{left}" y1="{y:.2f}" x2="{left+pw}" y2="{y:.2f}" stroke="#e6eaee" stroke-width="1"/>')
        lab = f"{v:.4g}" if abs(v) >= 1e-4 else ("0" if abs(v) < 1e-16 else f"{v:.2e}")
        p.append(f'<text x="{left-8}" y="{y+4:.2f}" text-anchor="end" font-size="11" fill="#555">{lab}</text>')
    # 纵向网格与刻度
    for i in range(7):
        v = xmin + (xmax - xmin) * i / 6
        x = X(v)
        p.append(f'<line x1="{x:.2f}" y1="{top}" x2="{x:.2f}" y2="{top+ph}" stroke="#eef1f4" stroke-width="1"/>')
        p.append(f'<text x="{x:.2f}" y="{top+ph+18:.2f}" text-anchor="middle" font-size="11" fill="#555">{v:.3g}</text>')
    p.append(f'<text x="{left+pw/2:.1f}" y="{height-8}" text-anchor="middle" font-size="12" fill="#444">t (s)</text>')
    p.append(f'<text x="16" y="{top+ph/2:.1f}" text-anchor="middle" font-size="12" fill="#444" '
             f'transform="rotate(-90 16 {top+ph/2:.1f})">{ylabel}</text>')
    return p, X, Y


def curves_svg(curves: dict, colors: list[str]) -> str:
    """四条端口位移时程曲线（纯 SVG）。"""
    width, height, left, right, top, bottom = 1040, 400, 76, 24, 24, 48
    xs = [p[0] for p in next(iter(curves.values()))]
    ys = [p[1] for pts in curves.values() for p in pts]
    xmin, xmax = min(xs), max(xs)
    ymax = max(abs(min(ys)), abs(max(ys))) * 1.10
    parts, X, Y = _frame(width, height, left, right, top, bottom, xmin, xmax, -ymax, ymax, "u₁ (m)")
    # 先画虚线（ANSYS），后画实线（FEM），重合时两者都可见
    order = list(curves)[::-1]
    for name in order:
        i = list(curves).index(name)
        pts = " ".join(f"{X(t):.2f},{Y(u):.2f}" for t, u in curves[name])
        dash = ' stroke-dasharray="7,4"' if i >= 2 else ""
        w = 2.3 if i == 0 else 1.6
        parts.append(f'<polyline points="{pts}" fill="none" stroke="{colors[i]}" '
                     f'stroke-width="{w}" stroke-linejoin="round"{dash}/>')
    return (f'<svg viewBox="0 0 {width} {height}" width="100%" style="max-width:{width}px;height:auto" '
            f'role="img" aria-label="四种模拟方式正弦力位移时程曲线，四者几乎完全重合">'
            + "".join(parts) + "</svg>")


def diff_svg(curves: dict) -> str:
    """FEM PORT 与 ANSYS CE 逐点差值放大图，让 0.05% 的数值差异可见。"""
    width, height, left, right, top, bottom = 1040, 230, 76, 24, 18, 44
    keys = list(curves)
    a, b = curves[keys[0]], curves[keys[2]]
    diffs = [(p[0], p[1] - q[1]) for p, q in zip(a, b)]
    xs = [t for t, _ in diffs]
    ds = [d for _, d in diffs]
    xmin, xmax = min(xs), max(xs)
    ymax = max(abs(min(ds)), abs(max(ds))) * 1.15
    parts, X, Y = _frame(width, height, left, right, top, bottom, xmin, xmax, -ymax, ymax, "Δu (m)")
    pts = " ".join(f"{X(t):.2f},{Y(d):.2f}" for t, d in diffs)
    parts.append(f'<polyline points="{pts}" fill="none" stroke="#A32D2D" stroke-width="1.8"/>')
    return (f'<svg viewBox="0 0 {width} {height}" width="100%" style="max-width:{width}px;height:auto" '
            f'role="img" aria-label="FEM 与 ANSYS 位移时程逐点差值放大图">'
            + "".join(parts) + "</svg>")


def main() -> None:
    curves = load_curves()
    errors = (HERE / "compare_td_report.txt").read_text(encoding="utf-8")
    colors = ["#185FA5", "#1D9E75", "#BA7517", "#A32D2D"]
    chart_svg = curves_svg(curves, colors)
    difference_svg = diff_svg(curves)
    curves_json = json.dumps(curves, ensure_ascii=False)

    html = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>惯容两种模拟方式 · 正弦力位移时程对拍</title>
<style>
body{{font-family:-apple-system,'Segoe UI',sans-serif;color:#222;max-width:1120px;margin:2rem auto;padding:0 1.5rem;line-height:1.6}}
h1{{font-size:22px;font-weight:600}} h2{{font-size:16px;font-weight:600;margin-top:2rem;border-bottom:1px solid #ddd;padding-bottom:6px}}
pre{{background:#f7f7f7;border:1px solid #e0e0e0;padding:14px;border-radius:8px;overflow-x:auto;font-size:12px;white-space:pre-wrap}}
.card{{background:#fff;border:1px solid #e0e0e0;border-radius:10px;padding:16px 20px;margin:1rem 0}}
.legend{{display:flex;flex-wrap:wrap;gap:18px;font-size:13px;margin:10px 0}}
.dot{{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:5px;vertical-align:middle}}
.kv{{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin:1rem 0}}
.kv div{{background:#f4f6f9;border-radius:8px;padding:12px}} .kv b{{display:block;font-size:19px}}
.kv span{{font-size:12px;color:#666}}
.note{{font-size:12px;color:#666;margin-top:8px}}
</style></head><body>
<h1>惯容两种模拟方式 · 正弦力位移时程对拍</h1>
<p>固定端口惯容 b=α²m₂=800 kg，α=2/4/8。对比 FEM-Eigen 两种端口表达（原生 INERTER / 等效质量 MASS）
与 ANSYS 两种方式（CE 质量放大 / 等效质量 MASS21）在同一正弦力下的主节点位移时程。</p>
<div class="kv">
<div><span>端口惯容 b</span><b>800 kg</b></div>
<div><span>端口自振频率</span><b>1.1863 Hz</b></div>
<div><span>激励</span><b>2 Hz × 3 周期</b></div>
<div><span>跨求解器最大相对差</span><b>5.0×10⁻⁴</b></div>
</div>
<h2>α=4 位移时程曲线（四方式重合）</h2>
<div class="card">
<div class="legend">
<span><i class="dot" style="background:{colors[0]}"></i>FEM PORT（原生 INERTER）</span>
<span><i class="dot" style="background:{colors[1]}"></i>FEM MASS（等效质量）</span>
<span><i class="dot" style="background:{colors[2]}"></i>ANSYS CE（质量放大，虚线）</span>
<span><i class="dot" style="background:{colors[3]}"></i>ANSYS EQMASS（等效质量，虚线）</span>
</div>
{chart_svg}
<p class="note">曲线按共同时刻每隔 4 点抽样（约 150 点）绘制；四条曲线重叠，虚线为 ANSYS，实线为 FEM-Eigen。</p>
</div>
<h2>逐点差值放大（FEM PORT − ANSYS CE）</h2>
<div class="card">
{difference_svg}
<p class="note">差值量级约 7×10⁻⁶ m（相对峰值约 5×10⁻⁴）；该图把差异放大到纵轴可见范围，便于判断误差分布。</p>
</div>
<h2>误差量化（全对比矩阵）</h2>
<pre>{errors}</pre>
<h2>结论</h2>
<div class="card">
<p><b>1. 同一求解器内，四方式端口时程完全一致。</b>FEM PORT 与 FEM MASS 逐点差 0（同一质量阵/刚度阵，
INERTER 的非对角质量与直接附加质量等价）；跨 α=2/4/8 逐点差 0。ANSYS CE 跨 α 差 0，
CE 与等效质量差 ≈1×10⁻¹²（数值舍入）。</p>
<p><b>2. 跨求解器最大相对差 5.0×10⁻⁴（0.05%），与 α 无关。</b>残余来自两家 Newmark 实现与时间步取整，
非物理差异。放大系数 α 只改内部状态（辅助行程 u₂=αu₁、辅助受力 F₂=(b/α)a₁），不改端口时程。</p>
<p><b>3. 端口等效 ≠ 内部物理等效。</b>原生 INERTER / 等效质量只有端口本构 F=b·a，无内部质量与行程概念；
ANSYS CE 机构真实质量 m₂=800/α² 随 α 变（200/50/12.5 kg），行程与受力各异，但端口不可区分。</p>
</div>
<script type="application/json" id="curve-data">{curves_json}</script>
</body></html>"""
    REPORT.write_text(html, encoding="utf-8")
    print(f"报告 -> {REPORT}  ({len(html)} bytes)")


if __name__ == "__main__":
    main()
