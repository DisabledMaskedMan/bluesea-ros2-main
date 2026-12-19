"""No ROS or real SDK imports: all camera operations are simulated."""
from collections import defaultdict, deque
import threading
import time
import unittest
from unittest.mock import Mock

from person_detect.controller import DetectionController, Settings


class FakeCamera:
    def __init__(self, running=False, ready=False):
        self.state = {
            'running': running, 'ready': ready, 'stop_complete': not running,
            'alarm_status': None, 'person_count': None,
        }
        self.actions = defaultdict(deque)
        self.calls = []
        self.lock = threading.Lock()
        self.active = 0
        self.max_active = 0

    def count(self, operation):
        with self.lock:
            return sum(name == operation for name, _ in self.calls)

    def update(self, **values):
        with self.lock:
            self.state.update(values)

    def _call(self, operation, timeout):
        with self.lock:
            self.calls.append((operation, timeout))
            self.active += 1
            self.max_active = max(self.max_active, self.active)
            action = self.actions[operation].popleft() if self.actions[operation] else None
        try:
            if isinstance(action, Exception):
                raise action
            if callable(action):
                return action()
            if action is not None:
                return action
            with self.lock:
                if operation == 'start':
                    self.state.update(running=True, ready=True, stop_complete=False)
                elif operation == 'stop':
                    self.state.update(running=False, ready=False, stop_complete=True)
                return dict(self.state)
        finally:
            with self.lock:
                self.active -= 1

    def start(self, timeout):
        return self._call('start', timeout)

    def stop(self, timeout):
        return self._call('stop', timeout)

    def status(self, timeout):
        return self._call('status', timeout)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.camera = FakeCamera()
        self.logger = Mock()
        self.settings = Settings(
            poll_interval=0.01, start_timeout=0.2,
            stop_timeout=0.3, status_timeout=0.1
        )
        self.controller = DetectionController(self.camera, self.settings, self.logger)
        self.releases = []

    def tearDown(self):
        for event in self.releases:
            event.set()
        self.controller.close()
        self.assertFalse(self.controller.alive)

    def wait(self, predicate):
        deadline = time.monotonic() + 3
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('Timed out waiting for simulated worker; calls=' + repr(self.camera.calls))
            threading.Event().wait(0.002)

    def start_worker(self):
        self.controller.start()
        self.wait(lambda: self.controller.actual_running is not None)

    def block(self, operation, result=None, error=None):
        entered = threading.Event()
        release = threading.Event()
        self.releases.append(release)

        def action():
            entered.set()
            if not release.wait(3):
                raise RuntimeError('test release timeout')
            if error is not None:
                raise error
            return result

        self.camera.actions[operation].append(action)
        return entered, release

    def test_startup_only_queries_even_if_detection_already_running(self):
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.start_worker()
        self.wait(lambda: self.camera.count('status') >= 3)
        self.assertEqual(self.camera.count('start'), 0)
        self.assertEqual(self.camera.count('stop'), 0)

    def test_normal_start_stop_and_timeouts_are_forwarded(self):
        self.start_worker()
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        self.controller.request(False)
        self.wait(lambda: self.camera.count('stop') == 1 and self.controller.actual_running is False)
        self.assertIn(('start', 0.2), self.camera.calls)
        self.assertIn(('stop', 0.3), self.camera.calls)
        self.assertIn(('status', 0.1), self.camera.calls)
        self.assertEqual(self.camera.max_active, 1)

    def test_repeated_commands_do_not_repeat_successful_transitions(self):
        self.start_worker()
        self.controller.request(False)
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        for _ in range(5):
            self.controller.request(True)
        self.wait(lambda: self.camera.count('status') >= 3)
        self.assertEqual(self.camera.count('start'), 1)
        self.controller.request(False)
        self.wait(lambda: self.controller.actual_running is False)
        baseline = self.camera.count('status')
        for _ in range(5):
            self.controller.request(False)
        self.wait(lambda: self.camera.count('status') > baseline + 1)
        self.assertEqual(self.camera.count('stop'), 1)

    def test_stop_received_during_start_is_executed_after_start(self):
        self.start_worker()
        entered, release = self.block('start', {'running': True, 'ready': True})
        self.controller.request(True)
        self.assertTrue(entered.wait(2))
        self.controller.request(False)
        release.set()
        self.wait(lambda: self.camera.count('stop') == 1 and self.controller.actual_running is False)
        operations = [name for name, _ in self.camera.calls if name != 'status']
        self.assertEqual(operations, ['start', 'stop'])
        self.assertEqual(self.camera.max_active, 1)

    def test_latest_pending_command_wins(self):
        entered, release = self.block('status', {'running': False, 'stop_complete': True})
        self.controller.start()
        self.assertTrue(entered.wait(2))
        self.controller.request(True)
        self.controller.request(False)
        release.set()
        self.wait(lambda: self.camera.count('status') >= 3)
        self.assertEqual(self.camera.count('start'), 0)
        self.assertEqual(self.camera.count('stop'), 0)

    def test_failed_start_does_not_overwrite_new_stop_command(self):
        self.start_worker()
        entered, release = self.block('start', error=TimeoutError('start timeout'))
        self.controller.request(True)
        self.assertTrue(entered.wait(2))
        # The detector can have started even when the SDK times out.
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.controller.request(False)
        release.set()
        self.wait(lambda: self.camera.count('stop') == 1 and self.controller.actual_running is False)
        names = [name for name, _ in self.camera.calls]
        self.assertEqual(names[names.index('start') + 1], 'status')
        self.assertEqual(self.camera.count('start'), 1)

    def test_new_start_command_is_not_lost_when_old_start_fails(self):
        self.start_worker()
        entered, release = self.block('start', error=TimeoutError())
        self.controller.request(True)
        self.assertTrue(entered.wait(2))
        self.controller.request(True)
        release.set()
        self.wait(lambda: self.camera.count('start') == 2 and self.controller.actual_running is True)

    def test_start_failure_requires_explicit_retry(self):
        self.camera.actions['start'].append(TimeoutError('timeout'))
        self.start_worker()
        self.controller.request(True)
        self.wait(lambda: self.camera.count('start') == 1)
        baseline = self.camera.count('status')
        self.wait(lambda: self.camera.count('status') > baseline + 2)
        self.assertEqual(self.camera.count('start'), 1)
        self.assertIs(self.controller.actual_running, False)
        self.controller.request(True)
        self.wait(lambda: self.camera.count('start') == 2 and self.controller.actual_running is True)

    def test_stop_failure_does_not_claim_stopped_or_retry_automatically(self):
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.camera.actions['stop'].append(TimeoutError('timeout'))
        self.start_worker()
        self.controller.request(False)
        self.wait(lambda: self.camera.count('stop') == 1)
        baseline = self.camera.count('status')
        self.wait(lambda: self.camera.count('status') > baseline + 2)
        self.assertIs(self.controller.actual_running, True)
        self.assertEqual(self.camera.count('stop'), 1)
        self.controller.request(False)
        self.wait(lambda: self.camera.count('stop') == 2 and self.controller.actual_running is False)

    def test_stop_requires_stop_complete_not_old_handover_fields(self):
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.camera.actions['stop'].append({
            'running': False, 'handover_complete': True, 'camera_stop_released': True
        })
        self.start_worker()
        self.controller.request(False)
        self.wait(lambda: self.logger.error.called)
        self.assertIn('stop_complete', self.logger.error.call_args[0][0])
        self.assertEqual(self.camera.count('stop'), 1)

    def test_stop_success_does_not_require_handover_or_release(self):
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.camera.actions['stop'].append({
            'running': False, 'stop_complete': True,
            'handover_complete': False, 'camera_stop_released': False
        })
        self.start_worker()
        self.controller.request(False)
        self.wait(lambda: self.camera.count('stop') == 1 and self.controller.actual_running is False)
        self.assertFalse(self.logger.error.called)

    def test_status_failure_marks_unknown_and_recovers(self):
        self.camera.actions['status'].extend([RuntimeError('offline')] * 10)
        self.controller.start()
        self.wait(lambda: self.logger.error.called)
        self.assertIsNone(self.controller.actual_running)
        self.wait(lambda: self.camera.count('status') >= 11)
        self.wait(lambda: self.controller.actual_running is False)
        self.assertEqual(self.camera.count('stop'), 0)

    def test_external_detector_exit_does_not_restart(self):
        self.start_worker()
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        self.camera.update(running=False, ready=False, stop_complete=True)
        self.wait(lambda: self.controller.actual_running is False)
        baseline = self.camera.count('status')
        self.wait(lambda: self.camera.count('status') > baseline + 1)
        self.assertEqual(self.camera.count('start'), 1)

    def test_close_waits_for_inflight_start_discards_stop_and_keeps_detection(self):
        self.start_worker()
        entered, release = self.block('start', {'running': True, 'ready': True})
        self.controller.request(True)
        self.assertTrue(entered.wait(2))
        self.controller.request(False)
        closer = threading.Thread(target=self.controller.close)
        closer.start()
        try:
            self.wait(lambda: self.controller._exit.is_set())
            self.assertTrue(closer.is_alive())
            release.set()
            closer.join(timeout=2)
            self.assertFalse(closer.is_alive())
            self.assertEqual(self.camera.count('stop'), 0)
            self.assertIs(self.controller.actual_running, True)
            self.assertFalse(self.controller.request(False))
        finally:
            release.set()
            closer.join(timeout=2)

    def test_idle_close_never_stops_existing_detection(self):
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.start_worker()
        self.controller.close()
        self.assertEqual(self.camera.count('stop'), 0)

    def test_close_before_start_and_multiple_close_are_safe(self):
        self.controller.close()
        self.controller.close()
        self.assertFalse(self.controller.request(True))
        with self.assertRaises(RuntimeError):
            self.controller.start()

    def test_invalid_command_rejected(self):
        for command in (0, 1, None, 'true'):
            with self.assertRaises(ValueError):
                self.controller.request(command)

    def test_invalid_status_responses_mark_state_unknown(self):
        self.camera.actions['status'].extend([{}, {'running': 0}, [], None])
        self.controller.start()
        self.wait(lambda: self.camera.count('status') >= 4)
        self.wait(lambda: self.controller.actual_running is False)
        self.assertGreaterEqual(self.logger.error.call_count, 3)
        self.assertEqual(self.camera.count('start'), 0)
        self.assertEqual(self.camera.count('stop'), 0)

    def test_running_but_not_ready_still_requires_start_confirmation(self):
        self.camera.update(running=True, ready=False, stop_complete=False)
        self.start_worker()
        self.controller.request(True)
        self.wait(lambda: self.camera.count('start') == 1)
        self.wait(lambda: self.controller._info.get('ready') is True)

    def test_unready_start_response_is_failure_without_automatic_retry(self):
        self.camera.actions['start'].append({'running': True, 'ready': False})
        self.start_worker()
        self.controller.request(True)
        self.wait(lambda: self.logger.error.called)
        baseline = self.camera.count('status')
        self.wait(lambda: self.camera.count('status') > baseline + 1)
        self.assertEqual(self.camera.count('start'), 1)

    def test_failure_is_unknown_until_status_returns(self):
        self.controller = DetectionController(
            self.camera, Settings(poll_interval=60.0), self.logger
        )
        self.camera.update(running=True, ready=True, stop_complete=False)
        self.start_worker()
        self.camera.actions['stop'].append(TimeoutError('uncertain stop'))
        entered, release = self.block('status', {'running': True, 'ready': True})
        self.controller.request(False)
        self.assertTrue(entered.wait(2))
        self.wait(lambda: self.logger.error.called)
        self.assertIsNone(self.controller.actual_running)
        release.set()
        self.wait(lambda: self.controller.actual_running is True)

    def test_shutdown_signal_is_nonblocking_and_discards_pending_commands(self):
        entered, release = self.block('status', {'running': False})
        self.controller.start()
        self.assertTrue(entered.wait(2))
        self.controller.request(True)
        self.controller.request_shutdown()
        self.assertTrue(self.controller.alive)
        self.assertFalse(self.controller.request(True))
        release.set()
        self.controller.close()
        self.assertEqual(self.camera.count('start'), 0)
        self.assertEqual(self.camera.count('stop'), 0)


class SettingsTests(unittest.TestCase):
    def test_defaults(self):
        settings = Settings()
        self.assertEqual(settings.direction, 'both')
        self.assertEqual(settings.start_timeout, 45.0)
        self.assertEqual(settings.stop_timeout, 30.0)
        self.assertEqual(settings.status_timeout, 5.0)

    def test_root_and_direction_validation(self):
        for root in ('relative', '', None):
            with self.assertRaises(ValueError):
                Settings(sdk_root=root)
        with self.assertRaises(ValueError):
            Settings(direction='fork_depth')
        self.assertEqual(Settings(direction='front').direction, 'front')

    def test_time_parameters_are_positive_finite_numbers(self):
        for name in ('poll_interval', 'start_timeout', 'stop_timeout', 'status_timeout'):
            for value in (0, -1, float('nan'), float('inf'), True, '1', None):
                with self.subTest(name=name, value=value):
                    with self.assertRaises(ValueError):
                        Settings(**{name: value})


if __name__ == '__main__':
    unittest.main()
