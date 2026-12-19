import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import install


class TestInstaller(unittest.TestCase):
  def test_only_clock_files(self):
    self.assertEqual(set(install.FILES), {
      "clock.py", "g8-clock-persist-restore.service",
      "g8-clock-persist-save.service", "g8-clock-persist-save.timer",
    })

  def test_refuses_active_openpilot(self):
    with patch.object(install.sys, "argv", ["install.py", "--seed-from-current-time"]), \
         patch.object(install.os, "geteuid", return_value=0), \
         patch.object(install.subprocess, "check_output", return_value="loaded\n"), \
         patch.object(install, "systemctl_active", return_value=True), \
         patch.object(install, "run") as run:
      with self.assertRaises(SystemExit) as exc:
        install.main()
      self.assertEqual(exc.exception.code, 1)
      run.assert_not_called()

  def test_refuses_existing_symlink(self):
    with tempfile.TemporaryDirectory() as td:
      path = Path(td) / "link"
      path.symlink_to(Path(td) / "missing")
      with self.assertRaises(RuntimeError):
        install.validate_existing(path)

  def test_atomic_copy_replaces_complete_file(self):
    with tempfile.TemporaryDirectory() as td:
      p = Path(td)
      src, dst = p / "src", p / "dst"
      src.write_text("new")
      dst.write_text("old")
      install.copy_atomic(src, dst)
      self.assertEqual(dst.read_text(), "new")
      self.assertEqual(dst.stat().st_mode & 0o777, 0o644)
      self.assertEqual(sorted(x.name for x in p.iterdir()), ["dst", "src"])


if __name__ == "__main__":
  unittest.main()
