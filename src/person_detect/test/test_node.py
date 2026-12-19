"""Use native ROS with a fake SDK; skip on hosts without ROS 2."""
import importlib.util
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import uuid

ROS_AVAILABLE = importlib.util.find_spec('rclpy') is not None
if ROS_AVAILABLE:
    import rclpy
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool
    from person_detect.node import PersonDetectNode


@unittest.skipUnless(ROS_AVAILABLE, 'ROS 2 rclpy is unavailable on this host')
class NodeTests(unittest.TestCase):
    def setUp(self):
        self.namespace = '/person_detect_test_' + uuid.uuid4().hex
        rclpy.init(args=['--ros-args', '-r', '__ns:=' + self.namespace])
        self.addCleanup(rclpy.try_shutdown)
        self.camera = Mock()
        self.camera.status.return_value = {
            'running': False, 'ready': False, 'stop_complete': True
        }
        self.camera.start.side_effect = lambda **kw: self._started(self.camera)
        self.camera.stop.side_effect = lambda **kw: self._stopped(self.camera)
        self.front = Mock()
        self.front.status.return_value = {'running': False, 'ready': False, 'stop_complete': True}
        self.front.start.side_effect = lambda **kw: self._started(self.front)
        self.front.stop.side_effect = lambda **kw: self._stopped(self.front)
        safety = SimpleNamespace(fork=self.camera, front=self.front)
        self.sdk = SimpleNamespace(
            __version__='1.4.0', __file__='mock SDK; no hardware',
            PersonSafety=Mock(return_value=safety)
        )
        loader = patch('person_detect.node.load_sdk', return_value=self.sdk)
        loader.start()
        self.addCleanup(loader.stop)
        self.node = PersonDetectNode()
        self.addCleanup(self.destroy_node)

    def _started(self, camera):
        camera.status.return_value = {'running': True, 'ready': True, 'stop_complete': False}
        return dict(camera.status.return_value)

    def _stopped(self, camera):
        camera.status.return_value = {'running': False, 'ready': False, 'stop_complete': True}
        return dict(camera.status.return_value)

    def destroy_node(self):
        if self.node is not None:
            self.node.destroy_node()
            self.node = None

    def wait(self, predicate):
        deadline = time.monotonic() + 5
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('Timed out waiting for ROS test operation')
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def test_startup_and_destruction_only_query_sdk(self):
        self.wait(lambda: self.camera.status.called)
        self.assertEqual(self.node.get_name(), 'person_detect_node')
        self.assertEqual(self.node.subscription.topic_name, self.namespace + '/person_detect')
        self.assertTrue(self.node.describe_parameter('direction').read_only)
        self.assertEqual(self.node.get_parameter('direction').value, 'both')
        self.assertEqual(self.node.get_parameter('start_timeout').value, 45.0)
        self.destroy_node()
        self.camera.start.assert_not_called()
        self.camera.stop.assert_not_called()

    def test_bool_messages_reach_worker_with_serial_sdk_calls(self):
        self.wait(lambda: self.node._controller.actual_running is False)
        publisher = self.node.create_publisher(Bool, 'person_detect', 10)
        self.wait(lambda: publisher.get_subscription_count() >= 1)
        publisher.publish(Bool(data=True))
        self.wait(lambda: self.node._controller.actual_running is True)
        publisher.publish(Bool(data=False))
        self.wait(lambda: self.camera.stop.called and self.node._controller.actual_running is False)
        self.camera.start.assert_called_once_with(timeout=45.0, coexist=True)
        self.front.start.assert_called_once_with(timeout=45.0, coexist=True)
        self.front.stop.assert_called_once_with(timeout=30.0)
        self.camera.stop.assert_called_once_with(timeout=30.0)

    def test_runtime_parameter_changes_are_rejected(self):
        result = self.node.set_parameters([Parameter('direction', value='front')])[0]
        self.assertFalse(result.successful)
        self.assertEqual(self.node.get_parameter('direction').value, 'both')

    def test_ros_shutdown_signals_worker_without_stopping_detection(self):
        self.wait(lambda: self.camera.status.called)
        controller = self.node._controller
        rclpy.shutdown()
        self.assertTrue(controller._exit.is_set())
        controller.close()
        self.assertFalse(controller.alive)
        self.camera.stop.assert_not_called()
        with patch.object(self.node, 'get_logger') as get_logger:
            self.destroy_node()
            get_logger.assert_not_called()


if __name__ == '__main__':
    unittest.main()
