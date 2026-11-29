import tempfile
import unittest
from pathlib import Path

from tools.bbt_processes import NODE_NAMES, node_commands, node_path


class ProcessContractTest(unittest.TestCase):
    def test_all_four_nodes_are_started_in_dependency_order(self):
        self.assertEqual(NODE_NAMES, (
            "referee_executor_node", "aim_executor_node",
            "navigation_executor_node", "bbt_decide_node",
        ))
        with tempfile.TemporaryDirectory() as tmp:
            commands = node_commands(Path(tmp) / "decision.yaml", "blue", "sim",
                                     Path(tmp) / "main.xml", Path(tmp) / "install")
            self.assertEqual(tuple(commands), NODE_NAMES)
            for name, command in commands.items():
                self.assertEqual(command[0], str(node_path(name, Path(tmp) / "install")))
                self.assertIn("data_source:=sim", command)
                if name in ("navigation_executor_node", "bbt_decide_node"):
                    self.assertIn("referee_protocol:='2027'", command)
            for name in ("navigation_executor_node", "bbt_decide_node"):
                self.assertIn("own_team:=blue", commands[name])
                self.assertIn(f"config_file:={tmp}/decision.yaml", commands[name])
            self.assertIn(f"tree_file:={tmp}/main.xml", commands["bbt_decide_node"])

    def test_invalid_team_and_source_are_rejected(self):
        with self.assertRaises(ValueError):
            node_commands(Path("x"), "auto", "sim")
        with self.assertRaises(ValueError):
            node_commands(Path("x"), "red", "fixture")


if __name__ == "__main__":
    unittest.main()
