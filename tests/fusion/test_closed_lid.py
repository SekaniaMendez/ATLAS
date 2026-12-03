"""Amphetamine ownership and restoration with a simulated app and clock."""
from contextlib import ExitStack
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/fusion"))
import closed_lid as lid
import run_session


class ClosedLidTests(unittest.TestCase):
    def setUp(self):
        self.app = lid.Session(3600, False, False, False, True)
        self.token = 5
        self.starts = []
        self.now = 2000
        self.notify = Mock()
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch.object(lid, "_state", side_effect=lambda: self.app))
        stack.enter_context(patch.object(lid, "_assertion", side_effect=lambda: self.token))
        stack.enter_context(patch.object(lid, "_set_option", side_effect=self.set_option))
        stack.enter_context(patch.object(lid, "_start", side_effect=self.start))
        self.verify = stack.enter_context(patch.object(lid, "_verify_lid"))
        self.tell = stack.enter_context(patch.object(lid, "_tell"))
        stack.enter_context(patch.object(lid.time, "time", side_effect=lambda: self.now))

    def set_option(self, command):
        if command.endswith("closed display mode"):
            self.app = replace(self.app, closed=command.startswith("enable"))
        else:
            self.app = replace(self.app, saver=command.startswith("allow"))

    def start(self, minutes, display):
        self.starts.append(minutes)
        self.token += 1
        self.app = lid.Session(minutes*60, False, False, display, False)

    def test_restore_through_exception_preserves_deadline_and_options(self):
        with self.assertRaisesRegex(ValueError, "captura"):
            with lid._protect(self.notify):
                self.assertTrue(self.app.closed)
                self.now += 1201
                raise ValueError("captura")
        self.assertEqual(self.starts, [0, 40])
        self.assertEqual(self.app, lid.Session(2400, False, False, False, True))

    def test_expired_and_initially_inactive(self):
        with lid._protect(self.notify):
            self.now += 3601
        self.tell.assert_called_once_with("end session")
        self.app = replace(self.app, remaining=-3)
        self.tell.reset_mock()
        with lid._protect(self.notify):
            pass
        self.tell.assert_called_once_with("end session")

    def test_reuse_existing_indefinite_and_leave_user_replacement(self):
        self.app = replace(self.app, remaining=0, closed=True)
        with lid._protect(self.notify):
            pass
        self.assertEqual(self.starts, [])
        self.verify.assert_called_once()
        self.app = replace(self.app, remaining=30)
        with lid._protect(self.notify):
            self.token += 1
        self.assertEqual(self.starts, [0])
        self.tell.assert_not_called()

    def test_options_changed_by_user_are_preserved(self):
        with lid._protect(self.notify):
            self.app = replace(self.app, display=not self.app.display)
        self.assertEqual(self.starts, [0])
        self.tell.assert_not_called()

    def test_cleanup_failure_does_not_mask_capture_failure(self):
        notify = Mock()
        with self.assertRaisesRegex(ValueError, "sensor"):
            with lid._protect(notify):
                lid._assertion.side_effect = RuntimeError("consulta fallida")
                raise ValueError("sensor")
        self.assertIn("consulta fallida", notify.call_args.args[0])

    def test_unsupported_and_failed_entry(self):
        for remaining, trigger in ((-2, False), (-1, True)):
            self.app = replace(self.app, remaining=remaining, trigger=trigger)
            with self.assertRaisesRegex(RuntimeError, "aplicación"):
                with lid._protect(self.notify):
                    self.fail("Unsupported timer unexpectedly accepted")
        self.assertFalse(self.starts)
        self.app = lid.Session(300, False, False, False, True)
        self.verify.side_effect = RuntimeError("macOS")
        with self.assertRaisesRegex(RuntimeError, "macOS"):
            with lid._protect(self.notify):
                self.fail("Capture ran without lid protection")
        self.assertEqual(self.starts, [0, 5])
        self.assertEqual(self.app, lid.Session(300, False, False, False, True))

    def test_lock_and_cli(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(lid.Path, "home", return_value=Path(directory)), \
                patch.object(lid, "check_amphetamine"):
            with lid.closed_lid(self.notify):
                with self.assertRaisesRegex(RuntimeError, "Otra captura"):
                    with lid.closed_lid(self.notify):
                        self.fail("Shared global session unexpectedly modified")
        self.assertFalse(run_session.arguments(["--tapa-cerrada", "--tapa-abierta"]).tapa_cerrada)
        self.assertTrue(run_session.arguments(["--tapa-abierta", "--tapa-cerrada"]).tapa_cerrada)


if __name__ == "__main__":
    unittest.main()
