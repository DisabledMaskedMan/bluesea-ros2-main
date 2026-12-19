"""Two fake cameras only; never import the real hardware SDK."""
import threading
import time
import unittest
from unittest.mock import Mock
from test_controller import FakeCamera
from person_detect.controller import DetectionController, Settings


class CoexistCamera(FakeCamera):
    def __init__(self):
        super().__init__()
        self.coexist = []

    def start(self, timeout, coexist=False):
        self.coexist.append(coexist)
        return super().start(timeout)


class DualControllerTests(unittest.TestCase):
    def setUp(self):
        self.fork, self.front = CoexistCamera(), CoexistCamera()
        self.controller = DetectionController({'fork': self.fork, 'front': self.front},
            Settings(poll_interval=.01), Mock())
        self.releases = []
        self.controller.start()
        self.wait(lambda: self.controller.actual_running is False)

    def tearDown(self):
        for event in self.releases:
            event.set()
        self.controller.close()

    def wait(self, predicate):
        deadline = time.monotonic()+3
        while not predicate():
            if time.monotonic() > deadline:
                self.fail('Timed out: '+repr(self.controller.direction_states))
            time.sleep(.002)

    def test_both_start_and_stop_and_duplicate_commands(self):
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        self.controller.request(True)
        self.wait(lambda: self.front.count('status') >= 4)
        self.assertEqual(self.fork.coexist, [True])
        self.assertEqual(self.front.coexist, [True])
        self.controller.request(False)
        self.wait(lambda: self.controller.actual_running is False)
        self.assertEqual(self.fork.count('stop'), 1)
        self.assertEqual(self.front.count('stop'), 1)

    def test_one_start_failure_does_not_block_other_and_requires_retry(self):
        self.fork.actions['start'].append(TimeoutError('uncertain start'))
        self.controller.request(True)
        self.wait(lambda: self.front.count('start') == 1)
        self.wait(lambda: self.front.count('status') >= 4)
        self.assertEqual(self.controller.direction_states, {'fork': False, 'front': True})
        self.assertEqual(self.fork.count('start'), 1)
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        self.assertEqual(self.front.count('start'), 1)

    def test_failed_stop_does_not_block_other_direction(self):
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        self.fork.actions['stop'].append(TimeoutError('uncertain stop'))
        self.controller.request(False)
        self.wait(lambda: self.front.count('stop') == 1)
        self.wait(lambda: self.controller.direction_states == {'fork': True, 'front': False})
        self.controller.request(False)
        self.wait(lambda: self.controller.actual_running is False)
        self.assertEqual(self.front.count('stop'), 1)

    def test_false_during_fork_start_skips_front_start(self):
        entered, release = threading.Event(), threading.Event()
        self.releases.append(release)
        def action():
            entered.set()
            release.wait(3)
            self.fork.update(running=True, ready=True, stop_complete=False)
            return dict(self.fork.state)
        self.fork.actions['start'].append(action)
        self.controller.request(True)
        self.assertTrue(entered.wait(2))
        self.controller.request(False)
        release.set()
        self.wait(lambda: self.fork.count('stop') == 1)
        self.wait(lambda: self.controller.actual_running is False)
        self.assertEqual(self.front.count('start'), 0)

    def test_external_exit_does_not_restart_and_close_does_not_stop(self):
        self.controller.request(True)
        self.wait(lambda: self.controller.actual_running is True)
        self.front.update(running=False, ready=False, stop_complete=True)
        self.wait(lambda: self.controller.direction_states['front'] is False)
        self.assertEqual(self.front.count('start'), 1)
        self.controller.close()
        self.assertEqual(self.fork.count('stop'), 0)
        self.assertEqual(self.front.count('stop'), 0)
