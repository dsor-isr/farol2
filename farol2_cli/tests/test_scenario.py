"""Tests for libexec/farol-scenario: scenario checks, NED -> Isaac ENU, and
the built-in simulator.

Plain Python with PyYAML; no ROS, Isaac or Docker needed.
Run: python3 -m unittest farol2_cli/tests/test_scenario.py
"""

import importlib.machinery
import importlib.util
import io
import math
from pathlib import Path
import sys
import unittest
from unittest import mock

SCRIPT = Path(__file__).resolve().parents[1] / "libexec" / "farol-scenario"
loader = importlib.machinery.SourceFileLoader("farol_scenario", str(SCRIPT))
spec = importlib.util.spec_from_loader("farol_scenario", loader)
scenario = importlib.util.module_from_spec(spec)
loader.exec_module(scenario)

CONFIGS = {"myellow/default": {"sim"}, "bluerov/default": {"sim"}, "nosim/default": set()}
WORLDS = {"lisbon.expo", "lisbon.belem"}
REPO = SCRIPT.parents[2]
REPO_WORLDS = {path.stem for path in (REPO / "farol2_sim" / "worlds").glob("*.yaml")}
REPO_CONFIGS = {
    f"{profile.parent.name}/{profile.name}": {flag for flag in ("sim",) if (profile / f"{flag}.yaml").is_file()}
    for profile in (REPO / "farol2_bringup" / "config").glob("*/*/")}
ISAAC_WORLDS = {"lisbon.expo", "sample.contained_calm"}


def make(vehicles, **top):
    return {"world": "lisbon.expo", "simulator": "isaac", "vehicles": vehicles, **top}


class ConversionTests(unittest.TestCase):
    def test_position_ned_to_enu(self):
        self.assertEqual(scenario.ned_to_enu([1, 2, 3]), [2, 1, -3])

    def test_yaw(self):
        cases = {0: math.pi / 2, 90: 0.0, 180: -math.pi / 2, -90: math.pi, 270: math.pi, 45: math.pi / 4}
        for ned, enu in cases.items():
            with self.subTest(yaw=ned):
                self.assertAlmostEqual(scenario.yaw_ned_to_enu(ned), enu)


class ParseTests(unittest.TestCase):
    def test_defaults(self):
        result = scenario.parse(make([{"name": "myellow"}]), CONFIGS)
        isaac, vehicles = result["isaac_json"], result["vehicles"]
        self.assertEqual((result["simulator"], result["world"], result["current"], result["speedup"]),
                         ("isaac", "lisbon.expo", None, None))
        self.assertEqual(isaac["world"], "dsor.worlds.lisbon.expo")
        self.assertNotIn("waves_enabled", isaac)
        self.assertEqual(isaac["vehicles"], [{
            "vessel": "dsor.vessels.myellow", "id": 0,
            "position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, math.pi / 2]}])
        self.assertEqual(vehicles, [{"name": "myellow", "id": 0, "config": "default",
                                     "position": [0.0, 0.0, 0.0], "yaw": 0.0}])

    def test_full_vehicle(self):
        result = scenario.parse(make(
            [{"name": "myellow", "id": 4, "position": [10, -2, 1.5], "yaw": 90, "config": "default"}],
        ), CONFIGS)
        isaac, vehicles = result["isaac_json"], result["vehicles"]
        self.assertEqual(isaac["vehicles"][0]["position"], [-2.0, 10.0, -1.5])
        self.assertEqual(isaac["vehicles"][0]["orientation"], [0.0, 0.0, 0.0])
        self.assertEqual(vehicles[0], {"name": "myellow", "id": 4, "config": "default",
                                       "position": [10.0, -2.0, 1.5], "yaw": 90.0})

    def test_waves(self):
        data = make([{"name": "myellow"}])
        data["isaac"] = {"waves": False}
        self.assertIs(scenario.parse(data)["isaac_json"]["waves_enabled"], False)

    def test_ids_default_to_list_position(self):
        vehicles = scenario.parse(make([{"name": "myellow", "id": 5}, {"name": "myellow"}, {"name": "bluerov"}]))["vehicles"]
        self.assertEqual([(v["name"], v["id"]) for v in vehicles], [("myellow", 5), ("myellow", 1), ("bluerov", 2)])

    def test_scenario_files_in_the_repository_are_valid(self):
        directory = SCRIPT.parents[2] / "farol2_bringup" / "scenarios"
        files = sorted(directory.glob("*.yaml"))
        self.assertTrue(files)
        for path in files:
            with self.subTest(scenario=path.name):
                data = scenario.yaml.safe_load(path.read_text())
                # Checked against this repository's vehicles and built-in worlds.
                result = scenario.parse(data, REPO_CONFIGS, None, REPO_WORLDS)
                if result["simulator"] == "isaac" and data["world"] in REPO_WORLDS:
                    scenario.parse(data, REPO_CONFIGS, "builtin", REPO_WORLDS)


class BuiltinTests(unittest.TestCase):
    def test_builtin_defaults(self):
        data = {"world": "lisbon.belem", "simulator": "builtin",
                "vehicles": [{"name": "myellow", "position": [1, 2, 0]}]}
        result = scenario.parse(data, CONFIGS, worlds=WORLDS)
        self.assertEqual((result["simulator"], result["world"], result["isaac_json"]),
                         ("builtin", "lisbon.belem", None))
        self.assertEqual((result["current"], result["speedup"]), ([0.0, 0.0], 1.0))
        self.assertEqual(result["vehicles"][0]["position"], [1.0, 2.0, 0.0])

    def test_builtin_current_and_speedup(self):
        data = make([{"name": "myellow"}], builtin={"current": {"speed": 0.2, "angle": 90}, "speedup": 2})
        result = scenario.parse(data, CONFIGS, "builtin", WORLDS)
        self.assertEqual((result["current"], result["speedup"]), ([0.2, 90.0], 2.0))

    def test_one_world_for_both_simulators(self):
        data = make([{"name": "myellow"}])
        self.assertEqual(scenario.parse(data, CONFIGS)["isaac_json"]["world"], "dsor.worlds.lisbon.expo")
        result = scenario.parse(data, CONFIGS, "builtin", WORLDS)
        self.assertEqual((result["simulator"], result["world"], result["isaac_json"]),
                         ("builtin", "lisbon.expo", None))

class ErrorTests(unittest.TestCase):
    def assertRefused(self, data, message, configs=CONFIGS, simulator=None):
        with self.assertRaisesRegex(scenario.ScenarioError, message):
            scenario.parse(data, configs, simulator, WORLDS, ISAAC_WORLDS)

    def test_empty_and_wrong_shape(self):
        self.assertRefused(None, "empty")
        self.assertRefused([1, 2], "must be a mapping")

    def test_simulator(self):
        self.assertRefused(make([{"name": "myellow"}], simulator="gazebo"), "simulator must be one of: isaac, builtin")
        self.assertRefused(make([{"name": "myellow"}]), "--sim must be one of", simulator="gazebo")

    def test_worlds(self):
        data = make([{"name": "myellow"}])
        del data["world"]
        self.assertRefused(data, "world must name a world")
        self.assertRefused(make([{"name": "myellow"}], world="lisbon/expo"), "world must name a world")
        self.assertRefused(make([{"name": "myellow"}], world="sample.contained_calm"),
                           "built-in simulator has no world 'sample.contained_calm'.*worlds: lisbon.belem, lisbon.expo",
                           simulator="builtin")
        self.assertRefused(make([{"name": "myellow"}], world="lisbon.belem"),
                           "Isaac Sim has no world 'lisbon.belem' \\(dsor.worlds.lisbon.belem\\)")

    def test_builtin_checks(self):
        builtin = {"world": "lisbon.expo", "simulator": "builtin", "vehicles": [{"name": "myellow"}]}
        self.assertRefused(dict(builtin, builtin={"world": "x"}), "builtin: unknown key 'world'")
        self.assertRefused(dict(builtin, builtin={"current": {"speed": -1}}), "current.speed must be a non-negative")
        self.assertRefused(dict(builtin, builtin={"current": {"angle": "east"}}), "current.angle must be a number")
        self.assertRefused(dict(builtin, builtin={"current": {"sped": 1}}), "builtin.current: unknown key 'sped'")
        self.assertRefused(dict(builtin, builtin={"speedup": 0}), "speedup must be a positive number")
        self.assertRefused(dict(builtin, vehicles=[{"name": "nosim"}]), "built-in simulator needs .*nosim/default/sim.yaml")
        # The other simulator's section is checked too, even when not used.
        self.assertRefused(make([{"name": "myellow"}], builtin={"wrld": "x"}), "builtin: unknown key 'wrld'")
        self.assertRefused(dict(builtin, isaac={"world": "x"}), "isaac: unknown key 'world'")

    def test_typos_are_reported(self):
        self.assertRefused(make([{"name": "myellow", "positon": [0, 0, 0]}]), r"vehicles\[0\]: unknown key 'positon'")
        self.assertRefused(make([{"name": "myellow"}], vehicle=[]), "unknown key 'vehicle'")

    def test_bad_values(self):
        self.assertRefused(make([{"name": "myellow", "position": [0, 0]}]), r"position must be \[north, east, down\]")
        self.assertRefused(make([{"name": "myellow", "yaw": "north"}]), "yaw must be a number")
        self.assertRefused(make([{"name": "myellow", "id": -1}]), "id must be a non-negative integer")
        self.assertRefused(make([{"name": "myellow", "id": True}]), "id must be a non-negative integer")
        self.assertRefused(make([{}]), "needs a name")
        self.assertRefused(make([]), "at least one vehicle")

    def test_duplicate_vehicle(self):
        self.assertRefused(make([{"name": "myellow", "id": 1}, {"name": "myellow"}]),
                           r"vehicles\[1\] is myellow1, like vehicles\[0\]")

    def test_unknown_vehicle_or_profile(self):
        self.assertRefused(make([{"name": "nemo"}]), "no farol2 vehicle 'nemo'")
        self.assertRefused(make([{"name": "myellow", "config": "fast"}]), "myellow has: myellow/default")

    def test_cpf_fleet_is_not_a_scenario_setting(self):
        self.assertRefused(make([{"name": "myellow", "cpf": "medusas"}]),
                           r"vehicles\[0\]\.cpf: CPF fleets are not set in scenarios any more: Polar assigns them")


class MainTests(unittest.TestCase):
    def run_main(self, text, *args):
        out, err = io.StringIO(), io.StringIO()
        with mock.patch.object(sys, "stdin", io.StringIO(text)), \
                mock.patch.object(sys, "stdout", out), mock.patch.object(sys, "stderr", err):
            status = scenario.main(list(args))
        return status, out.getvalue(), err.getvalue()

    def test_output_lines(self):
        text = ("world: w\nsimulator: isaac\nvehicles:\n  - {name: myellow}\n"
                "  - {name: bluerov, id: 7, position: [1, -2, 0.5], yaw: 90}\n")
        status, out, _ = self.run_main(text, "--config", "myellow/default:sim", "--config", "bluerov/default:sim")
        self.assertEqual(status, 0)
        lines = out.splitlines()
        self.assertEqual(lines[:2], ["simulator isaac", "world w"])
        self.assertTrue(lines[2].startswith('isaac-json {"world": "dsor.worlds.w"'))
        self.assertEqual(lines[3:], ["vehicle myellow 0 default 0.0 0.0 0.0 0.0",
                                     "vehicle bluerov 7 default 1.0 -2.0 0.5 90.0"])

    def test_output_lines_builtin(self):
        text = "world: w\nsimulator: isaac\nbuiltin: {current: {speed: 0.5}}\nvehicles: [{name: myellow}]\n"
        status, out, _ = self.run_main(text, "--sim", "builtin", "--world", "w")
        self.assertEqual(status, 0)
        self.assertEqual(out.splitlines(), ["simulator builtin", "world w", "builtin-current 0.5 0.0",
                                            "builtin-speedup 1.0", "vehicle myellow 0 default 0.0 0.0 0.0 0.0"])

    def test_error_names_the_file(self):
        status, out, err = self.run_main("world: w\nvehicles: [\n", "--file", "broken.yaml")
        self.assertEqual(status, 1)
        self.assertEqual(out, "")
        self.assertIn("farol: broken.yaml: not valid YAML", err)


if __name__ == "__main__":
    unittest.main()
