"""Exercise the shipped launcher without starting controller hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

LAUNCHER = Path(sys.argv.pop(1)).resolve()
LIBRARY = Path(sys.argv.pop(1)).resolve()


class LauncherTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="startup-login-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.launcher = self.root / "kaanhbin"
        shutil.copy2(LAUNCHER, self.launcher)
        (self.root / "startup_login").mkdir()
        self.library = self.root / "startup_login/libkaanh_startup_login.so"
        self.library.symlink_to(LIBRARY)
        (self.root / "joint_tracking").mkdir()
        self.tracking = self.root / "joint_tracking/libtimed_aj_plan.so"
        # A loadable DSO suffices here; actual registration is tested separately.
        self.tracking.symlink_to(LIBRARY)
        self.controller = self.root / "kaanhbin.sdk-2.5.10.6"
        self.controller.write_text(
            '#!/bin/sh\n'
            'printf "%s\\n" "$KAANH_STARTUP_AUTO_LOGIN" "$LD_PRELOAD" "$PWD" "$TIMED_AJ_RECORD_DIR" "$@"\n'
        )
        self.controller.chmod(0o755)
        self.env = dict(os.environ)
        self.env.pop("KAANH_STARTUP_AUTO_LOGIN", None)
        self.env.pop("LD_PRELOAD", None)
        self.env.pop("TIMED_AJ_RECORD_DIR", None)

    def launch(self):
        return subprocess.run(
            [str(self.launcher), "--example", "argument with spaces"],
            cwd=self.root, env=self.env, text=True, capture_output=True,
            timeout=10,
        )

    def test_default_login_and_argument_forwarding(self):
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        lines=result.stdout.splitlines()
        self.assertEqual(lines[:3], ["1", str(self.tracking)+":"+str(self.library), str(self.root)])
        self.assertTrue(Path(lines[3]).is_dir())
        self.assertTrue(lines[3].startswith(str(self.root / "log/joint_tracking")+"/"))
        self.assertEqual(lines[4:], ["--example", "argument with spaces"])

    def test_custom_record_directory(self):
        self.env["TIMED_AJ_RECORD_DIR"]="custom/records"
        result=self.launch()
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue((self.root/"custom/records").is_dir())

    def test_missing_tracking_library(self):
        self.tracking.unlink()
        result=self.launch()
        self.assertNotEqual(result.returncode,0)
        self.assertIn("Timed tracking library missing:",result.stderr)

    def test_explicit_opt_out(self):
        self.env["KAANH_STARTUP_AUTO_LOGIN"] = "0"
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[0], "0")

    def test_empty_setting_uses_default(self):
        self.env["KAANH_STARTUP_AUTO_LOGIN"] = ""
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[0], "1")

    def test_missing_controller(self):
        self.controller.unlink()
        result = self.launch()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Controller executable missing:", result.stderr)

    def test_missing_library(self):
        self.library.unlink()
        result = self.launch()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Recorder library missing:", result.stderr)


if __name__ == "__main__":
    unittest.main()
