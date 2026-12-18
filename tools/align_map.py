#!/usr/bin/env python3
"""离线拟合 Nav2 map -> 官方图(decision) 相似变换，并写入 maps.yaml（BBT 版）。

规则依据 docs/decision-logic.md 第 4 节、15.1 节（与 27BT_UC 同方向）：
- 使用实地 map 图与官方图上的洞中心对应点求解：
    p_official = scale * R(rotation_deg) * p_map + translation
- 红蓝两局共用同一份变换（本工具无 --team 参数）。
- 验收阈值：点残差 <= 0.05 m，留一残差（>=3 点时）<= 0.10 m；超限不写入 maps.yaml。
- 神秘地图（unofficial_mystery）关闭两类标定，不允许写入变换。
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import yaml

TOOLS = Path(__file__).resolve().parent
DEFAULT_MAPS_YAML = TOOLS.parent / "src/bbt_decide/config/maps.yaml"
DEFAULT_MAX_POINT_RESIDUAL = 0.05
DEFAULT_MAX_LOO_RESIDUAL = 0.10


def load_tunnel_centers(maps_yaml: Path, map_type: str) -> dict[str, tuple[float, float]]:
    doc = yaml.safe_load(maps_yaml.read_text(encoding="utf-8")) or {}
    maps = doc.get("maps") or {}
    if map_type not in maps:
        raise ValueError(f"maps.yaml 中找不到地图 {map_type}")
    tunnels = ((maps[map_type].get("point_tables") or {}).get("enable_tunnel_true") or {}).get("tunnels") or []
    out: dict[str, tuple[float, float]] = {}
    for entry in tunnels:
        tid = entry.get("id")
        center = entry.get("center")
        if tid and isinstance(center, list) and len(center) == 2:
            out[str(tid)] = (float(center[0]), float(center[1]))
    return out


def load_samples_from_profile(maps_yaml: Path, map_type: str) -> list[tuple[str, tuple[float, float], tuple[float, float]]]:
    doc = yaml.safe_load(maps_yaml.read_text(encoding="utf-8")) or {}
    maps = doc.get("maps") or {}
    if map_type not in maps:
        raise ValueError(f"maps.yaml 中找不到地图 {map_type}")
    cal = maps[map_type].get("calibration") or {}
    samples = cal.get("tunnel_center_samples") or []
    out: list[tuple[str, tuple[float, float], tuple[float, float]]] = []
    for idx, entry in enumerate(samples):
        name = str(entry.get("tunnel") or f"sample_{idx + 1}")
        off = entry.get("official_center_xy")
        fmap = entry.get("field_map_center_xy")
        if not (isinstance(off, list) and len(off) == 2 and isinstance(fmap, list) and len(fmap) == 2):
            raise ValueError(f"tunnel_center_samples[{idx}] 坐标格式错误")
        p = (float(fmap[0]), float(fmap[1]))
        q = (float(off[0]), float(off[1]))
        if not all(math.isfinite(v) for v in (*p, *q)):
            raise ValueError(f"tunnel_center_samples[{idx}] 含非有限坐标")
        out.append((name, p, q))
    return out


def load_pairs_from_csv(csv_path: Path, tunnel_centers: dict[str, tuple[float, float]]) -> list[tuple[str, tuple[float, float], tuple[float, float]]]:
    out: list[tuple[str, tuple[float, float], tuple[float, float]]] = []
    with csv_path.open("r", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            name = (row.get("id") or row.get("tunnel") or "").strip()
            ox = (row.get("official_x") or row.get("field_x") or "").strip()
            oy = (row.get("official_y") or row.get("field_y") or "").strip()
            if ox and oy:
                q = (float(ox), float(oy))
            elif name in tunnel_centers:
                q = tunnel_centers[name]
            else:
                raise ValueError(f"标定点 {name or '(无 id)'} 不在过洞表里；请补充 official_x,official_y")
            p = (float(row["map_x"]), float(row["map_y"]))
            if not all(math.isfinite(v) for v in (*p, *q)):
                raise ValueError(f"标定点 {name or '(无 id)'} 含非有限坐标")
            out.append((name or f"anchor_{len(out) + 1}", p, q))
    return out


def solve(pairs: list[tuple[tuple[float, float], tuple[float, float]]],
          use_scale: bool = False,
          fixed_yaw_deg: float | None = None) -> tuple[float, float, float, float]:
    """最小二乘求解 Nav2 map -> 官方图(decision) 相似变换 (theta_rad, scale, tx, ty)。"""
    n = len(pairs)
    if n < 1:
        raise ValueError("至少需要 1 对标定点")
    if n < 2 and fixed_yaw_deg is None:
        raise ValueError("单个标定点必须同时提供 --dyaw-deg")
    if fixed_yaw_deg is not None and not math.isfinite(fixed_yaw_deg):
        raise ValueError("--dyaw-deg 必须是有限数字")

    px = sum(p[0] for p, _ in pairs) / n
    py = sum(p[1] for p, _ in pairs) / n
    qx = sum(q[0] for _, q in pairs) / n
    qy = sum(q[1] for _, q in pairs) / n
    num = den = sxx = 0.0
    for p, q in pairs:
        ax, ay = p[0] - px, p[1] - py
        bx, by = q[0] - qx, q[1] - qy
        num += ax * by - ay * bx
        den += ax * bx + ay * by
        sxx += ax * ax + ay * ay
    if n >= 2 and fixed_yaw_deg is None and sxx <= 1e-12:
        raise ValueError("标定点必须分布在不同位置，才能解旋转")

    theta = math.radians(fixed_yaw_deg) if fixed_yaw_deg is not None else math.atan2(num, den)
    scale = 1.0
    if use_scale:
        if sxx <= 1e-12:
            raise ValueError("标定点分布退化，无法解算尺度")
        if fixed_yaw_deg is None:
            scale = math.hypot(num, den) / sxx
        else:
            c, sn = math.cos(theta), math.sin(theta)
            dot = sum(
                (p[0] - px) * (c * (q[0] - qx) + sn * (q[1] - qy))
                + (p[1] - py) * (-sn * (q[0] - qx) + c * (q[1] - qy))
                for p, q in pairs
            )
            scale = dot / sxx
        if not math.isfinite(scale) or scale <= 0.0:
            raise ValueError("解出的尺度必须为正有限数，请检查标定点或 --dyaw-deg")

    c, sn = math.cos(theta), math.sin(theta)
    tx = qx - scale * (c * px - sn * py)
    ty = qy - scale * (sn * px + c * py)
    return theta, scale, tx, ty


def residuals(pairs: list[tuple[tuple[float, float], tuple[float, float]]],
              theta: float, scale: float, tx: float, ty: float) -> list[float]:
    c, sn = math.cos(theta), math.sin(theta)
    out: list[float] = []
    for p, q in pairs:
        mx = scale * (c * p[0] - sn * p[1]) + tx
        my = scale * (sn * p[0] + c * p[1]) + ty
        out.append(math.hypot(mx - q[0], my - q[1]))
    return out


def leave_one_out_residuals(pairs: list[tuple[tuple[float, float], tuple[float, float]]],
                            use_scale: bool = False,
                            fixed_yaw_deg: float | None = None) -> list[float]:
    if len(pairs) < 3:
        return []
    out: list[float] = []
    for idx in range(len(pairs)):
        subset = pairs[:idx] + pairs[idx + 1:]
        theta, scale, tx, ty = solve(subset, use_scale=use_scale, fixed_yaw_deg=fixed_yaw_deg)
        out.append(residuals([pairs[idx]], theta, scale, tx, ty)[0])
    return out


def _find_map_entry(mapping: yaml.MappingNode, key: str) -> tuple[yaml.ScalarNode, yaml.Node] | None:
    for k, v in mapping.value:
        if isinstance(k, yaml.ScalarNode) and k.value == key:
            return k, v
    return None


def write_maps_transform(maps_yaml: Path, map_type: str, scale: float,
                         rotation_deg: float, tx: float, ty: float) -> None:
    text = maps_yaml.read_text(encoding="utf-8")
    root = yaml.compose(text)
    if not isinstance(root, yaml.MappingNode):
        raise ValueError("maps.yaml 根节点必须是 YAML mapping")
    maps_entry = _find_map_entry(root, "maps")
    if not maps_entry or not isinstance(maps_entry[1], yaml.MappingNode):
        raise ValueError("maps.yaml 缺少 maps 映射")
    prof_entry = _find_map_entry(maps_entry[1], map_type)
    if not prof_entry or not isinstance(prof_entry[1], yaml.MappingNode):
        raise ValueError(f"maps.yaml 中找不到地图 {map_type}")
    cal_entry = _find_map_entry(prof_entry[1], "calibration")
    if not cal_entry or not isinstance(cal_entry[1], yaml.MappingNode):
        raise ValueError(f"地图 {map_type} 缺少 calibration 块")

    cal_node = cal_entry[1]
    tf_entry = _find_map_entry(cal_node, "transform")
    formatted = (
        f"transform: {{scale: {scale:.6f}, rotation_deg: {rotation_deg:.6f}, "
        f"translation: [{tx:.6f}, {ty:.6f}]}}"
    )
    if tf_entry:
        k_node, v_node = tf_entry
        if v_node.start_mark.index < k_node.end_mark.index:
            raise ValueError("transform 使用了 YAML alias，请先展开后再写入")
        end = v_node.end_mark.index
        if isinstance(v_node, yaml.MappingNode) and not v_node.flow_style and v_node.value:
            end = v_node.value[-1][1].end_mark.index
        new_text = text[:k_node.start_mark.index] + formatted + text[end:]
    else:
        indent = " " * cal_node.value[0][0].start_mark.column if cal_node.value else "      "
        insert_at = cal_node.value[-1][1].end_mark.index if cal_node.value else cal_node.end_mark.index
        line_end = text.find("\n", insert_at)
        insert_at = line_end if line_end != -1 else len(text)
        new_text = text[:insert_at] + f"\n{indent}{formatted}" + text[insert_at:]

    if not new_text.endswith("\n"):
        new_text += "\n"
    yaml.safe_load(new_text)
    maps_yaml.write_text(new_text, encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pairs", nargs="?", help="可选 CSV 对应表：id,map_x,map_y（省略时从 maps.yaml 的 tunnel_center_samples 读取）")
    ap.add_argument("--maps", default=str(DEFAULT_MAPS_YAML), help="maps.yaml 路径")
    ap.add_argument("--map-type", choices=("UC", "UL"), default="UC", help="地图类型（神秘地图关闭标定）")
    ap.add_argument("--write", action="store_true", help="残差合格后把变换写入 maps.yaml")
    ap.add_argument("--scale", action="store_true", help="同时解算相似缩放（默认固定 1.0）")
    ap.add_argument("--dyaw-deg", type=float, help="已知角度时允许单点标定平移")
    ap.add_argument("--max-point-residual", type=float, default=DEFAULT_MAX_POINT_RESIDUAL)
    ap.add_argument("--max-loo-residual", type=float, default=DEFAULT_MAX_LOO_RESIDUAL)
    args = ap.parse_args()

    maps_path = Path(args.maps)
    try:
        if args.pairs:
            centers = load_tunnel_centers(maps_path, args.map_type)
            named_pairs = load_pairs_from_csv(Path(args.pairs), centers)
        else:
            named_pairs = load_samples_from_profile(maps_path, args.map_type)
            if not (2 <= len(named_pairs) <= 6):
                raise ValueError(f"tunnel_center_samples 需要 2 到 6 条，当前有 {len(named_pairs)} 条")
        pairs = [(p, q) for _, p, q in named_pairs]
        theta, scale, tx, ty = solve(pairs, use_scale=args.scale, fixed_yaw_deg=args.dyaw_deg)
    except ValueError as exc:
        sys.exit(str(exc))

    rot_deg = math.degrees(theta)
    pt_res = residuals(pairs, theta, scale, tx, ty)
    loo_res = leave_one_out_residuals(pairs, use_scale=args.scale, fixed_yaw_deg=args.dyaw_deg)

    print(f"[{args.map_type}] scale={scale:.6f}  rotation_deg={rot_deg:.4f}  translation=[{tx:.4f}, {ty:.4f}]")
    for (name, _, _), err in zip(named_pairs, pt_res):
        print(f"  点残差 {name}: {err:.4f} m")
    for (name, _, _), err in zip(named_pairs, loo_res):
        print(f"  留一残差 {name}: {err:.4f} m")

    if any(r > args.max_point_residual for r in pt_res):
        sys.exit(f"点残差超过验收阈值 {args.max_point_residual:.3f} m，拒绝生成变换")
    if any(r > args.max_loo_residual for r in loo_res):
        sys.exit(f"留一残差超过验收阈值 {args.max_loo_residual:.3f} m，拒绝生成变换")

    if args.write:
        write_maps_transform(maps_path, args.map_type, scale, rot_deg, tx, ty)
        print(f"已写入 {maps_path} -> maps.{args.map_type}.calibration.transform")
    else:
        print("(加 --write 写入 maps.yaml)")


if __name__ == "__main__":
    main()
