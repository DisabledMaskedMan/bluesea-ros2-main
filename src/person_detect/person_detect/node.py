"""ROS 2 Bool adapter; SDK calls run exclusively on a background worker."""
import sys

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

from .controller import DetectionController, Settings
from .sdk_loader import load_sdk


class PersonDetectNode(Node):
    def __init__(self):
        super().__init__('person_detect_node')
        self._controller = None
        try:
            defaults = Settings()
            values = {}
            for name in Settings.__dataclass_fields__:
                parameter = self.declare_parameter(
                    name, getattr(defaults, name),
                    ParameterDescriptor(read_only=True, description='仅在节点启动时读取')
                )
                values[name] = parameter.value
            settings = Settings(**values)
            self.get_logger().info('正在初始化人员安全 SDK...')
            sdk = load_sdk(settings.sdk_root)
            self.safety = sdk.PersonSafety(settings.sdk_root)
            directions = ('fork', 'front') if settings.direction == 'both' else (settings.direction,)
            self.cameras = {name: getattr(self.safety, name) for name in directions}
            self.get_logger().info(
                'SDK {} | {} | 方向:{}'.format(
                    sdk.__version__, sdk.__file__, settings.direction
                )
            )
            self._controller = DetectionController(
                self.cameras, settings, self.get_logger()
            )
            self.subscription = self.create_subscription(
                Bool, 'person_detect', self.topic_callback, 10
            )
            self.context.on_shutdown(self._controller.request_shutdown)
            self._controller.start()
            self.get_logger().info(
                '节点已启动，等待 person_detect 指令 (true/false)；'
                '启动只查询状态，退出不会自动停止检测。'
            )
        except BaseException:
            if self._controller is not None:
                self._controller.close()
            super().destroy_node()
            raise

    def topic_callback(self, msg):
        if self._controller.request(msg.data):
            self.get_logger().info('收到指令: ' + ('启动' if msg.data else '停止'))

    def destroy_node(self):
        if self._controller is not None:
            message = (
                '节点正在退出：丢弃待处理指令，等待当前 SDK 调用结束；保留检测。'
            )
            if self.context.ok():
                self.get_logger().info(message)
            else:
                print(message, file=sys.stderr)
            self._controller.close()
            self._controller = None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    result = 0
    try:
        node = PersonDetectNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        print('person_detect_node 启动或运行失败: ' + str(exc), file=sys.stderr)
        result = 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return result


if __name__ == '__main__':
    sys.exit(main())
