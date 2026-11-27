"""Run after `make`: python3 -m unittest discover -s tests -v.

Requires PyYAML. All generated configurations/results stay under ignored output/.
"""

import copy
import math
from pathlib import Path
import subprocess
import tempfile
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]


class NativeOptionsTests(unittest.TestCase):
    def setUp(self):
        (ROOT / "output").mkdir(exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(prefix="native-options-", dir=ROOT / "output")
        self.folder = Path(self.temp.name)
        self.base = yaml.safe_load((ROOT / "tests_2D/test_sff_smoke.yaml").read_text())
        self.runs = 0

    def tearDown(self):
        self.temp.cleanup()

    def run_config(self, config):
        config = copy.deepcopy(config)
        self.runs += 1
        iteration = 7100 + self.runs
        out = self.folder / str(self.runs)
        out.mkdir()
        for value in config["save"].values():
            value["path"] = str(out.relative_to(ROOT) / Path(value["path"]).name)
        path = out / "input.yaml"
        path.write_text(yaml.safe_dump(config))
        result = subprocess.run(
            [str(ROOT / "release/main"), str(path), str(iteration)],
            cwd=ROOT, capture_output=True, text=True, timeout=120,
        )
        (out / "run.log").write_text(result.stdout + result.stderr)
        return result, out / f"tour_{iteration}.tri"

    def test_legacy_example_without_new_options(self):
        result, tour = self.run_config(self.base)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue(tour.is_file())

    def test_native_root_reversal_and_sampled_endpoints(self):
        binary = self.folder / "geometry-test"
        command = [
            "g++", "-std=c++17", "-O0", "-I.", "-Ilib/rapid-2.01",
            "-Ilib/gdip/gdip/include", "-Ilib/RapidQuadrocopterTrajectories/C++",
            "tests/test_native_geometry.cpp", "obj/release/point-types.o",
            "obj/release/vector-types.o", "obj/release/common.o",
            "-Llib/rapid-2.01", "-Llib/gdip/gdip/lib", "-Llib/RapidQuadrocopterTrajectories/lib",
            "-lgmp", "-lRAPID", "-llz4", "-lyaml-cpp", "-lopendubins_core", "-lquad-trajectories",
            "-o", str(binary),
        ]
        compiled = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=120)
        self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
        result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_seed_repeatability_fixed_pose_and_forward_geometry(self):
        self.base["problem"].update({"seed": 1, "fix-start-heading": True})
        self.base["cities"][0] = "[0; 0; 0.7]"
        first, path = self.run_config(self.base)
        second, repeated = self.run_config(self.base)
        self.assertEqual(first.returncode, 0, first.stdout + first.stderr)
        self.assertEqual(second.returncode, 0, second.stdout + second.stderr)
        self.assertEqual(path.read_bytes(), repeated.read_bytes())
        segments = [list(map(float, row.split())) for row in path.read_text().splitlines()
                    if row.strip() and not row.startswith("#")]
        self.assertGreater(len(segments), 10)
        self.assertEqual(segments[0][:2], [0.0, 0.0])
        self.assertEqual(segments[-1][3:5], [0.0, 0.0])
        self.assertAlmostEqual(segments[0][2], 0.7)
        self.assertAlmostEqual(segments[-1][5], 0.7)
        for index, row in enumerate(segments):
            self.assertTrue(all(math.isfinite(value) for value in row))
            dx, dy = row[3] - row[0], row[4] - row[1]
            self.assertLessEqual(math.hypot(dx, dy), 0.20000001)
            delta = (row[5] - row[2] + math.pi) % (2 * math.pi) - math.pi
            middle_heading = row[2] + delta / 2
            self.assertGreaterEqual(dx * math.cos(middle_heading) + dy * math.sin(middle_heading), -1e-9)
            if index:
                self.assertEqual(segments[index - 1][3:5], row[:2])

    def test_seed_domain(self):
        for value in (-1, 18446744073709551616, "not-a-seed"):
            with self.subTest(value=value):
                self.base["problem"]["seed"] = value
                result, _ = self.run_config(self.base)
                self.assertEqual(result.returncode, 1)
                self.assertIn("unsigned 64-bit", result.stderr)
        for value in (0, 18446744073709551615):
            with self.subTest(value=value):
                self.base["problem"].update({"seed": value, "iterations": 0})
                result, _ = self.run_config(self.base)
                self.assertIn(f"Random seed: {value}", result.stdout)
                self.assertNotIn("unsigned 64-bit", result.stderr)

    def test_fixed_heading_rejects_single_goal(self):
        self.base["problem"]["fix-start-heading"] = True
        self.base["goal"] = "[5; 8; 0]"
        result, _ = self.run_config(self.base)
        self.assertEqual(result.returncode, 1)
        self.assertIn("fix-start-heading requires multi-goal 2DDubins", result.stderr)

    def test_unavailable_paths_fail_cleanly(self):
        self.base["problem"].update({"seed": 1, "iterations": 0})
        result, tour = self.run_config(self.base)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertFalse(tour.exists())
        self.assertIn("TSP solver", result.stderr)

    def test_empty_duplicate_and_split_cluster_tours_fail_cleanly(self):
        self.base["problem"]["seed"] = 1
        for sequence in ([], [1, 1, 2, 3, 4, 5], [1, 3, 2, 4, 5, 6]):
            with self.subTest(sequence=sequence):
                fake = self.folder / "fake-lkh.py"
                fake.write_text(
                    "#!/usr/bin/env python3\nfrom pathlib import Path\nimport sys\n"
                    "params = Path(sys.argv[1]).read_text().splitlines()\n"
                    "dest = next(row.split('=', 1)[1].strip() for row in params if row.startswith('TOUR_FILE'))\n"
                    f"Path(dest).write_text('TYPE : TOUR\\nTOUR_SECTION\\n' + ''.join(str(x)+'\\n' for x in {sequence!r}) + '-1\\nEOF\\n')\n"
                )
                fake.chmod(0o755)
                self.base["TSP-solver"]["path"] = str(fake.relative_to(ROOT))
                result, tour = self.run_config(self.base)
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertFalse(tour.exists())
                self.assertIn("complete Dubins tour", result.stderr)


if __name__ == "__main__":
    unittest.main()
