"""Competition task-code parser for the smart-transport track."""

from __future__ import annotations

from dataclasses import dataclass

COLOR_NAMES = {
    1: "红",
    2: "黄",
    3: "蓝",
    4: "绿",
    5: "黑",
    6: "白",
}


@dataclass(frozen=True)
class BatchPlan:
    batch_index: int
    colors: tuple[int, int, int]
    rough_rings: tuple[int, int, int]
    storage_rings: tuple[int, int, int]
    stacked: bool


@dataclass(frozen=True)
class CompetitionTask:
    raw_code: str
    batch1: BatchPlan
    batch2: BatchPlan
    color_to_storage_ring: dict[int, int]


def _parse_group_colors(token: str, label: str) -> tuple[int, int, int]:
    if len(token) != 3 or not token.isascii() or not token.isdigit():
        raise ValueError(f"{label}必须是3位数字，实际为 {token!r}")
    vals = tuple(int(ch) for ch in token)
    if any(v < 1 or v > 6 for v in vals) or len(set(vals)) != 3:
        raise ValueError(f"{label}颜色编号必须为1..6且互不重复，实际为 {token!r}")
    return vals


def _parse_group_rings(token: str, label: str) -> tuple[int, int, int]:
    if len(token) != 3 or not token.isascii() or not token.isdigit():
        raise ValueError(f"{label}必须是3位数字，实际为 {token!r}")
    vals = tuple(int(ch) for ch in token)
    if set(vals) != {1, 2, 3}:
        raise ValueError(f"{label}圆环号必须是1/2/3的全排列，实际为 {token!r}")
    return vals


def parse_task_code(text: str) -> CompetitionTask:
    """Parse ``C1C2C3+R1R2R3+D1D2D3+S1S2S3`` into Batch 1 & Batch 2 plans.

    Batch 2 storage placement must stack each material onto the Batch 1 material
    of matching color, so its storage ring sequence is derived from
    ``color_to_storage_ring``.
    """
    raw = str(text or "").strip()
    parts = raw.split("+")
    if len(parts) != 4:
        raise ValueError(f"任务码必须为4组+号分隔，实际为 {raw!r}")

    c1 = _parse_group_colors(parts[0], "第1批颜色")
    r1 = _parse_group_rings(parts[1], "第1批圆环")
    c2 = _parse_group_colors(parts[2], "第2批颜色")
    r2 = _parse_group_rings(parts[3], "第2批粗加工圆环")

    if set(c2) != set(c1):
        raise ValueError(f"第2批颜色集合必须与第1批一致：{parts[0]} vs {parts[2]}")

    color_to_storage_ring = {color: ring for color, ring in zip(c1, r1)}
    storage2 = tuple(color_to_storage_ring[color] for color in c2)

    return CompetitionTask(
        raw_code=raw,
        batch1=BatchPlan(
            batch_index=1,
            colors=c1,
            rough_rings=r1,
            storage_rings=r1,
            stacked=False,
        ),
        batch2=BatchPlan(
            batch_index=2,
            colors=c2,
            rough_rings=r2,
            storage_rings=(storage2[0], storage2[1], storage2[2]),
            stacked=True,
        ),
        color_to_storage_ring=color_to_storage_ring,
    )
