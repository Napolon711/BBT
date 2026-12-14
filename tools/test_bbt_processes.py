import tempfile
import unittest
from pathlib import Path

from tools.bbt_processes import NODE_NAMES, READY_TOPICS, node_commands, node_path


class ProcessContractTest(unittest.TestCase):
    def test_all_four_nodes_are_started_in_dependency_order(self):
        self.assertEqual(NODE_NAMES, (
            "referee_executor_node", "aim_executor_node",
            "navigation_executor_node", "bbt_decide_node",
        ))
        self.assertIn(("/referee/state", 1, 2), READY_TOPICS)
        with tempfile.TemporaryDirectory() as tmp:
            commands = node_commands(
                map_type="UC", enable_tunnel=False, own_team="blue",
                maps_file=Path(tmp) / "maps.yaml",
                params_file=Path(tmp) / "decision_params.yaml",
                tree_file=Path(tmp) / "decision.xml",
                install_root=Path(tmp) / "install",
            )
            self.assertEqual(tuple(commands), NODE_NAMES)
            for name, command in commands.items():
                self.assertEqual(command[0], str(node_path(name, Path(tmp) / "install")))
                self.assertFalse(any("data_source" in arg for arg in command))

            ref_cmd = commands["referee_executor_node"]
            self.assertIn("own_team:=blue", ref_cmd)
            self.assertIn("enable_red_blue_calibration:=true", ref_cmd)

            self.assertEqual(commands["aim_executor_node"],
                             [str(node_path("aim_executor_node", Path(tmp) / "install"))])

            for name in ("navigation_executor_node", "bbt_decide_node"):
                cmd = commands[name]
                self.assertIn("map_type:=UC", cmd)
                self.assertIn("enable_tunnel:=false", cmd)
                self.assertIn(f"maps_file:={tmp}/maps.yaml", cmd)
                self.assertFalse(any("own_team" in arg for arg in cmd))

            self.assertIn(f"params_file:={tmp}/decision_params.yaml", commands["bbt_decide_node"])
            self.assertIn(f"tree_file:={tmp}/decision.xml", commands["bbt_decide_node"])

    def test_mystery_map_disables_red_blue_calibration_by_default(self):
        commands = node_commands(map_type="unofficial_mystery", enable_tunnel=False, own_team="red")
        self.assertIn("enable_red_blue_calibration:=false", commands["referee_executor_node"])

    def test_reads_red_blue_calibration_from_maps_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            maps_path = Path(tmp) / "maps.yaml"
            maps_path.write_text(
                "maps:\n"
                "  UC:\n"
                "    calibration:\n"
                "      enable_red_blue_calibration: false\n",
                encoding="utf-8",
            )
            commands = node_commands(
                map_type="UC", enable_tunnel=False, own_team="blue", maps_file=maps_path
            )
            self.assertIn("enable_red_blue_calibration:=false", commands["referee_executor_node"])

    def test_invalid_map_and_team_are_rejected(self):
        with self.assertRaises(ValueError):
            node_commands(map_type="UNKNOWN")
        with self.assertRaises(ValueError):
            node_commands(own_team="auto")


if __name__ == "__main__":
    unittest.main()
