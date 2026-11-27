"""Tests the runner's process isolation, resource limits and CLI safeguards."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('run_mission', ROOT / 'tools/run_mission.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


class MissionRunnerTests(unittest.TestCase):
    def test_process_limits(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            code, status, _ = runner.run_limited(
                [sys.executable, '-c', 'print("ok")'], path / 'ok.log', 2, 128 * 1024**2)
            self.assertEqual((code, status), (0, 'finished'))
            self.assertEqual((path / 'ok.log').read_text().strip(), 'ok')
            code, status, elapsed = runner.run_limited(
                [sys.executable, '-c', 'import time; time.sleep(5)'],
                path / 'timeout.log', .1, 128 * 1024**2)
            self.assertEqual((code, status), (124, 'timeout'))
            self.assertLess(elapsed, 3)
            code, _, _ = runner.run_limited(
                [sys.executable, '-c', 'x=bytearray(256*1024**2)'],
                path / 'memory.log', 2, 128 * 1024**2)
            self.assertNotEqual(code, 0)
            self.assertIn('MemoryError', (path / 'memory.log').read_text())

    def test_reject_bad_configuration_and_existing_output(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            existing = path / 'keep.txt'
            existing.write_text('preserve')
            for args in (['--headings', '9'], ['--seed', '-1'], ['--timeout', '0'],
                         ['--timeout', 'inf'], ['--timeout', 'nan'], ['--memory-gib', 'nan'],
                         ['--memory-gib', 'inf'],
                         ['--output-dir', str(path)]):
                result = subprocess.run([sys.executable, str(ROOT / 'tools/run_mission.py'), *args],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 2, result.stderr)
            self.assertEqual(existing.read_text(), 'preserve')
            self.assertEqual(len(list(path.iterdir())), 1)


if __name__ == '__main__':
    unittest.main()
