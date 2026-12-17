"""2D 预应力束分段控制点线形（第一版：LINE / PARABOLA）。

设计口径：s 为沿束所在梁链的累计里程，e 相对梁形心向上为正。内核旧
E1/E2/F 采用“向下为正”，本模块只在生成 ``Prestress2D.profile`` 时集中换号，
不让界面、数据表与内核各自记一套符号。
"""

from __future__ import annotations

import csv
import io
import math
from dataclasses import dataclass
from typing import Any, Literal

from pydantic import BaseModel, Field, field_validator, model_validator

TENDON_PROFILE_SCHEMA = "bridgestudio.tendon_profile"
TENDON_PROFILE_VERSION = 1


class TendonPoint(BaseModel):
    s: float
    e: float                       # 相对梁形心，向上为正

    @field_validator("s", "e")
    @classmethod
    def _finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("控制点坐标必须有限")
        return float(v)


class TendonSegment(BaseModel):
    start: int
    end: int
    shape: Literal["LINE", "PARABOLA"] = "PARABOLA"
    sag: float = 0.0              # 相对两端弦线中点的附加偏心，向上为正

    @field_validator("sag")
    @classmethod
    def _finite_sag(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("sag 必须有限")
        return float(v)

    @model_validator(mode="after")
    def _line_sag(self) -> "TendonSegment":
        if self.shape == "LINE" and self.sag != 0.0:
            raise ValueError("LINE 段的 sag 必须为 0")
        return self


class TendonProfile(BaseModel):
    schema_version: int = TENDON_PROFILE_VERSION
    id: int = 1
    name: str = ""
    reference: str = "beam_centroid"
    points: list[TendonPoint] = Field(min_length=2)
    segments: list[TendonSegment] = Field(default_factory=list)

    @model_validator(mode="after")
    def _validate_chain(self) -> "TendonProfile":
        if self.schema_version != TENDON_PROFILE_VERSION:
            raise ValueError(f"不支持的束线模式版本：{self.schema_version}")
        for a, b in zip(self.points, self.points[1:]):
            if b.s - a.s <= 1e-9:
                raise ValueError("控制点里程 s 必须严格递增")
        nseg = len(self.points) - 1
        if not self.segments:
            self.segments = [TendonSegment(start=i, end=i + 1, shape="PARABOLA", sag=0.0)
                             for i in range(nseg)]
        if len(self.segments) != nseg:
            raise ValueError("段数必须等于控制点数减 1")
        for i, seg in enumerate(self.segments):
            if seg.start != i or seg.end != i + 1:
                raise ValueError("segments 必须按控制点顺序逐段连续：0→1→…")
        return self

    @property
    def length(self) -> float:
        return self.points[-1].s - self.points[0].s

    def evaluate(self, s: float) -> tuple[float, int, float]:
        """返回 (e, segment_index, ξ)；范围外拒绝，不延长线。"""
        s = float(s)
        tol = 1e-9 * max(1.0, self.length)
        if s < self.points[0].s - tol or s > self.points[-1].s + tol:
            raise ValueError(f"里程 s={s:g} 超出束线范围 "
                             f"[{self.points[0].s:g}, {self.points[-1].s:g}]")
        for i, seg in enumerate(self.segments):
            a, b = self.points[seg.start], self.points[seg.end]
            if s <= b.s + tol:
                xi = min(1.0, max(0.0, (s - a.s) / (b.s - a.s)))
                e = a.e + (b.e - a.e) * xi
                if seg.shape == "PARABOLA":
                    e += 4.0 * seg.sag * xi * (1.0 - xi)
                return e, i, xi
        return self.points[-1].e, len(self.segments) - 1, 1.0

    def sample(self, stations: list[float], *, max_error: float = 0.002,
               max_step: float | None = None, max_depth: int = 12) -> list["TendonSample"]:
        """按指定梁节点里程采样；对曲率段按弦线误差自适应补点。"""
        if max_error <= 0:
            raise ValueError("max_error 必须 > 0")
        s0, s1 = self.points[0].s, self.points[-1].s
        req = sorted({min(s1, max(s0, float(s))) for s in stations})
        req = sorted(set(req + [s0, s1]))
        chosen = set(req)
        # 对每对已知采样点，若段内曲线偏离端点弦线过大或步长过大则递归补中点。
        def refine(a: float, b: float, depth: int) -> None:
            if b - a <= 1e-12:
                return
            mid = 0.5 * (a + b)
            ea = self.evaluate(a)[0]; eb = self.evaluate(b)[0]
            em = self.evaluate(mid)[0]
            error = abs(em - 0.5 * (ea + eb))
            too_long = max_step is not None and (b - a) > max_step + 1e-12
            if depth < max_depth and (error > max_error or too_long):
                chosen.add(mid)
                refine(a, mid, depth + 1); refine(mid, b, depth + 1)
        for a, b in zip(req, req[1:]):
            refine(a, b, 0)
        out: list[TendonSample] = []
        for s in sorted(chosen):
            e, seg, _ = self.evaluate(s)
            out.append(TendonSample(s=s, e=e, segment=seg))
        return out

    def to_dict(self) -> dict[str, Any]:
        return {"schema": TENDON_PROFILE_SCHEMA,
                "schema_version": self.schema_version, **self.model_dump()}

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "TendonProfile":
        if not isinstance(d, dict) or d.get("schema") != TENDON_PROFILE_SCHEMA:
            raise ValueError("不是 bridgestudio.tendon_profile 文件")
        return cls.model_validate({k: v for k, v in d.items() if k != "schema"})

    @classmethod
    def from_kernel_legacy(cls, *, length: float, e1_down: float,
                           e2_down: float, sag_down: float = 0.0,
                           id: int = 1, name: str = "") -> "TendonProfile":
        """把旧 E1/E2/F（向下为正）转换为统一向上为正的快捷线形。"""
        return cls(
            id=id, name=name,
            points=[TendonPoint(s=0.0, e=-float(e1_down)),
                    TendonPoint(s=float(length), e=-float(e2_down))],
            segments=[TendonSegment(start=0, end=1, shape="PARABOLA",
                                    sag=-float(sag_down))])

    @classmethod
    def from_rows(cls, rows: list[dict[str, Any]], *, id: int = 1,
                  name: str = "") -> "TendonProfile":
        """由界面/CSV 行构造：首行的 shape/sag 忽略，后续每行描述前一段。"""
        if not isinstance(rows, list) or len(rows) < 2:
            raise ValueError("至少需要两个控制点")
        pts: list[TendonPoint] = []
        segs: list[TendonSegment] = []
        for i, row in enumerate(rows):
            if not isinstance(row, dict):
                raise ValueError(f"第 {i + 1} 个控制点不是对象")
            try:
                pt = TendonPoint(s=row["s"], e=row["e"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"第 {i + 1} 个控制点缺少有效 s/e") from exc
            pts.append(pt)
            if i > 0:
                shape = str(row.get("shape") or "PARABOLA").upper()
                try:
                    segs.append(TendonSegment(
                        start=i - 1, end=i, shape=shape,
                        sag=float(row.get("sag", 0.0) or 0.0)))
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"第 {i + 1} 行曲线段非法：{exc}") from exc
        return cls(id=id, name=name, points=pts, segments=segs)

    def to_rows(self) -> list[dict[str, Any]]:
        rows: list[dict[str, Any]] = []
        for i, p in enumerate(self.points):
            seg = self.segments[i - 1] if i > 0 else None
            rows.append({"s": p.s, "e": p.e,
                         "shape": seg.shape if seg else "PARABOLA",
                         "sag": seg.sag if seg else 0.0})
        return rows


@dataclass(frozen=True)
class TendonSample:
    s: float
    e: float
    segment: int


def _element_chain_stations(spec: Any, elems: list[int]) -> tuple[list[float], float]:
    nodes = {int(n.id): n for n in spec.nodes}
    elements = {int(e.id): e for e in spec.elements}
    if not elems:
        raise ValueError("ELEM 列表为空")
    chain: list[int] = []
    for i, eid in enumerate(elems):
        e = elements.get(int(eid))
        if e is None:
            raise ValueError(f"预应力束引用了不存在的单元 {eid}")
        n1, n2 = int(e.n1), int(e.n2)
        if i == 0:
            chain = [n1, n2]
        else:
            if n1 != chain[-1]:
                raise ValueError("预应力束 ELEM 必须按节点顺序连续")
            chain.append(n2)
    stations = [0.0]
    for a, b in zip(chain, chain[1:]):
        na, nb = nodes[a], nodes[b]
        stations.append(stations[-1] + math.hypot(float(nb.x - na.x),
                                                  float(nb.y - na.y)))
    return stations, stations[-1]


def apply_to_tendon(profile: TendonProfile, tendon: Any, spec: Any) -> list[float]:
    """把控制点线形离散到 tendon.elems 的每个梁节点并写回 kernel profile。"""
    stations, length = _element_chain_stations(spec, list(tendon.elems))
    tol = max(1e-6, 1e-4 * length)
    if abs(profile.points[0].s) > tol or abs(profile.points[-1].s - length) > tol:
        raise ValueError(
            f"束线里程范围 [{profile.points[0].s:g}, {profile.points[-1].s:g}] "
            f"与梁链长度 {length:g} m 不一致")
    # 内核 PROFILE 契约要求单元数+1 个节点值，节点值直接由解析曲线求取。
    # 结构网格之间的曲线由相邻筋段弦线近似；当前第一版不在梁单元内部
    # 追加无对应梁节点的独立筋节点，避免把高阶嵌入关系伪装成已有能力。
    kernel_profile = [-profile.evaluate(s)[0] for s in stations]
    tendon.method = "TENDON"
    tendon.F = 0.0
    tendon.E1 = kernel_profile[0]
    tendon.E2 = kernel_profile[-1]
    tendon.profile = kernel_profile
    return kernel_profile


def preview_figure(profile: TendonProfile, title: str | None = None):
    """轻量预览：梁形心水平线、束线、控制点。"""
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(8, 2.4))
    ax.axhline(0.0, color="#666666", lw=1.0, label="梁形心参考线")
    n = 201
    xs = [profile.points[0].s + profile.length * i / (n - 1) for i in range(n)]
    ys = [profile.evaluate(s)[0] for s in xs]
    ax.plot(xs, ys, color="#B33A3A", lw=1.8, label="钢束线形")
    ax.scatter([p.s for p in profile.points], [p.e for p in profile.points],
               color="#B33A3A", s=22, zorder=3)
    ax.set_xlabel("沿梁链累计里程 s (m)")
    ax.set_ylabel("相对形心偏心 e (m，向上为正)")
    ax.set_title(title or profile.name or f"预应力束 #{profile.id}")
    ax.grid(alpha=0.25); ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    return fig


def points_csv(profile: TendonProfile) -> str:
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["s", "e", "shape", "sag"])
    for row in profile.to_rows():
        w.writerow([row["s"], row["e"], row["shape"], row["sag"]])
    return buf.getvalue()
