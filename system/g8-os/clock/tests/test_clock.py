import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import clock


class TestClockPersistence(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.directory = Path(self.temp.name)
    self.saved = 1797638400  # plausible verified time
    self.n = self.saved - 150 * 86400

  def store(self):
    return clock.ClockStore(self.directory, owner=os.geteuid())

  def test_seed_save_and_offline_boot(self):
    set_calls = []
    with self.store() as store:
      self.assertEqual(clock.seed(store, self.saved), self.saved)
      self.assertEqual(clock.save(store, self.saved + 60), ("saved", self.saved + 60))
      self.assertEqual(clock.restore(store, self.n, set_calls.append), ("restored", self.saved + 60))
      self.assertEqual(set_calls, [self.saved + 60])
      self.assertEqual(store.read(), self.saved + 60)
    self.assertEqual((self.directory / clock.STATE).stat().st_mode & 0o777, 0o600)

  def test_save_wrong_july_date_does_not_clobber(self):
    with self.store() as store:
      clock.seed(store, self.saved)
      self.assertEqual(clock.save(store, self.n), ("kept", self.saved))
      self.assertEqual(store.read(), self.saved)

  def test_never_moves_backwards_or_near_floor(self):
    with self.store() as store:
      clock.seed(store, self.saved)
      for now in (self.saved - 30, self.saved, self.saved + 1000):
        self.assertEqual(clock.restore(store, now, lambda _: self.fail("unwanted clock change"))[0],
                         "already_at_or_near_floor")

  def test_missing_seed_not_automatically_created(self):
    with self.store() as store:
      for call in (lambda: clock.save(store, self.saved),
                   lambda: clock.restore(store, self.n, lambda _: self.fail("clock changed"))):
        with self.assertRaises(clock.ClockError):
          call()
      self.assertIsNone(store.read())

  def test_repeating_install_preserves_forward_state_and_rejects_bad_seed(self):
    with self.store() as store:
      clock.seed(store, self.saved)
      self.assertEqual(clock.seed(store, self.saved + 10), self.saved + 10)
      with self.assertRaises(clock.ClockError):
        clock.seed(store, self.n)
      self.assertEqual(store.read(), self.saved + 10)

  def test_bad_epoch_formats_and_bounds(self):
    for raw in (b"", b"bad", b"0", b"-1797638400", b"9999999999", b"1577836800",
                b"1797638400\n1797638400", b"1797638400; date"):
      with self.subTest(raw=raw), self.assertRaises(clock.ClockError):
        clock.parse_epoch(raw)
    with self.store() as store:
      for now in (0, clock.MAX_EPOCH + 1):
        with self.assertRaises(clock.ClockError):
          clock.seed(store, now)
      self.assertIsNone(store.read())

  def test_corrupt_state_not_used_or_overwritten(self):
    p = self.directory / clock.STATE
    p.write_text("broken\n")
    p.chmod(0o600)
    with self.store() as store:
      with self.assertRaises(clock.ClockError):
        clock.save(store, self.saved)
      with self.assertRaises(clock.ClockError):
        clock.restore(store, self.n, lambda _: self.fail("clock changed"))
    self.assertEqual(p.read_text(), "broken\n")

  def test_symlink_state_rejected(self):
    other = self.directory / "other"
    other.write_text(str(self.saved))
    (self.directory / clock.STATE).symlink_to(other)
    with self.store() as store, self.assertRaises(OSError):
      store.read()

  def test_unsafe_directory_and_file_permissions(self):
    self.directory.chmod(0o755)
    with self.assertRaises(clock.ClockError):
      with self.store():
        self.fail("opened unsafe directory")
    self.directory.chmod(0o700)
    with self.store() as store:
      clock.seed(store, self.saved)
      (self.directory / clock.STATE).chmod(0o644)
      with self.assertRaises(clock.ClockError):
        store.read()

  def test_failed_atomic_write_keeps_old_time(self):
    with self.store() as store:
      clock.seed(store, self.saved)
      with patch.object(clock.os, "replace", side_effect=OSError("mock write failure")):
        with self.assertRaises(OSError):
          clock.save(store, self.saved + 60)
      self.assertEqual(store.read(), self.saved)
      self.assertEqual([p.name for p in self.directory.iterdir()], [clock.STATE])

  def test_restore_command_only_for_plausible_epoch(self):
    with patch.object(clock.subprocess, "run") as run:
      with self.assertRaises(clock.ClockError):
        clock.set_system_time(0)
      run.assert_not_called()
      clock.set_system_time(self.saved)
      run.assert_called_once_with(["/usr/bin/date", "-u", "-s", f"@{self.saved}"], check=True)


if __name__ == "__main__":
  unittest.main()
