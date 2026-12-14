import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

from tools import align_map


SAMPLE_MAPS = """# 注释保留检查
maps:
  UC:
    calibration:
      enable_red_blue_calibration: true
      enable_official_to_map_calibration: true
      transform: {scale: 1.0, rotation_deg: 0.0, translation: [0.0, 0.0]}
      tunnel_center_samples: []
    point_tables:
      enable_tunnel_true:
        tunnels:
          - id: own_road_tunnel
            center: [9.32, 2.15]
          - id: enemy_road_tunnel
            center: [18.68, 12.85]
          - id: own_far_tunnel
            center: [13.98, 14.44]
"""


class AlignMapTests(unittest.TestCase):
    def test_solve_map_to_official_similarity(self):
        map_pts = [(9.32, 2.15), (18.68, 12.85), (13.98, 14.44)]
        yaw = math.radians(37.0)
        scale = 1.02
        c, s = scale * math.cos(yaw), scale * math.sin(yaw)
        pairs = [(p, (c * p[0] - s * p[1] + 3.25, s * p[0] + c * p[1] - 4.75)) for p in map_pts]
        theta, solved_scale, tx, ty = align_map.solve(pairs, use_scale=True)
        self.assertAlmostEqual(math.degrees(theta), 37.0)
        self.assertAlmostEqual(solved_scale, 1.02)
        self.assertAlmostEqual(tx, 3.25)
        self.assertAlmostEqual(ty, -4.75)
        self.assertLess(max(align_map.residuals(pairs, theta, solved_scale, tx, ty)), 1e-9)
        self.assertLess(max(align_map.leave_one_out_residuals(pairs, use_scale=True)), 1e-9)

    def test_single_point_requires_fixed_yaw(self):
        pairs = [((1.0, 2.0), (0.0, 0.0))]
        with self.assertRaises(ValueError):
            align_map.solve(pairs)
        theta, scale, tx, ty = align_map.solve(pairs, fixed_yaw_deg=90.0)
        self.assertAlmostEqual(math.degrees(theta), 90.0)
        self.assertEqual(scale, 1.0)
        self.assertAlmostEqual(tx, 2.0)
        self.assertAlmostEqual(ty, -1.0)

    def test_cli_writes_transform_to_maps_yaml_and_preserves_comments(self):
        with tempfile.TemporaryDirectory() as temp:
            maps_path = Path(temp) / "maps.yaml"
            maps_path.write_text(SAMPLE_MAPS, encoding="utf-8")
            pairs_csv = Path(temp) / "pairs.csv"
            yaw = math.radians(90.0)
            c, s = math.cos(yaw), math.sin(yaw)
            rows = ["id,map_x,map_y"]
            for tid, off in (("own_road_tunnel", (9.32, 2.15)),
                             ("enemy_road_tunnel", (18.68, 12.85)),
                             ("own_far_tunnel", (13.98, 14.44))):
                # official = R(90) * map + (1.5, -2.0) => map = R(-90) * (official - (1.5, -2.0))
                dx, dy = off[0] - 1.5, off[1] + 2.0
                mx, my = c * dx + s * dy, -s * dx + c * dy
                rows.append(f"{tid},{mx:.6f},{my:.6f}")
            pairs_csv.write_text("\n".join(rows) + "\n", encoding="utf-8")

            res = subprocess.run([
                sys.executable, str(Path(align_map.__file__)),
                str(pairs_csv), "--maps", str(maps_path), "--map-type", "UC", "--write",
            ], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)

            updated_text = maps_path.read_text(encoding="utf-8")
            self.assertIn("# 注释保留检查", updated_text)
            doc = yaml.safe_load(updated_text)
            tf = doc["maps"]["UC"]["calibration"]["transform"]
            self.assertAlmostEqual(tf["scale"], 1.0, places=4)
            self.assertAlmostEqual(tf["rotation_deg"], 90.0, places=4)
            self.assertAlmostEqual(tf["translation"][0], 1.5, places=4)
            self.assertAlmostEqual(tf["translation"][1], -2.0, places=4)

    def test_cli_rejects_excess_residual_without_modifying_maps_yaml(self):
        with tempfile.TemporaryDirectory() as temp:
            maps_path = Path(temp) / "maps.yaml"
            maps_path.write_text(SAMPLE_MAPS, encoding="utf-8")
            pairs_csv = Path(temp) / "pairs.csv"
            # 第 3 个点故意偏离 0.5 m
            pairs_csv.write_text(
                "id,map_x,map_y\n"
                "own_road_tunnel,9.32,2.15\n"
                "enemy_road_tunnel,18.68,12.85\n"
                "own_far_tunnel,13.98,14.94\n",
                encoding="utf-8",
            )
            res = subprocess.run([
                sys.executable, str(Path(align_map.__file__)),
                str(pairs_csv), "--maps", str(maps_path), "--map-type", "UC", "--write",
            ], capture_output=True, text=True)
            self.assertNotEqual(res.returncode, 0)
            self.assertEqual(maps_path.read_text(encoding="utf-8"), SAMPLE_MAPS)

    def test_solve_rejects_non_positive_scale(self):
        # 角度与标定点反向（固定旋转 180 度）时解出的尺度为负，必须拒绝
        pairs = [((0.0, 0.0), (0.0, 0.0)), ((1.0, 0.0), (1.0, 0.0))]
        with self.assertRaises(ValueError):
            align_map.solve(pairs, use_scale=True, fixed_yaw_deg=180.0)

    def test_write_maps_transform_inserts_after_inline_comment(self):
        sample_without_tf = """maps:
  UC:
    calibration:
      enable_red_blue_calibration: true
      enable_official_to_map_calibration: true   # 保留此行尾注释
"""
        with tempfile.TemporaryDirectory() as temp:
            maps_path = Path(temp) / "maps.yaml"
            maps_path.write_text(sample_without_tf, encoding="utf-8")
            align_map.write_maps_transform(maps_path, "UC", 1.0, 15.0, 1.0, -2.0)
            updated = maps_path.read_text(encoding="utf-8")
            self.assertIn("enable_official_to_map_calibration: true   # 保留此行尾注释\n", updated)
            doc = yaml.safe_load(updated)
            tf = doc["maps"]["UC"]["calibration"]["transform"]
            self.assertAlmostEqual(tf["rotation_deg"], 15.0, places=4)


if __name__ == "__main__":
    unittest.main()
