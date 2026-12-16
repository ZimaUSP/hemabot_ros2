"""Gateway ROS do contrato comum /cmd_vel e /odom."""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from hema_bringup.motion import MotionSafety


class MotionGateway(Node):
    """Limita comandos, aplica watchdog e oferece odometria no topico comum."""

    def __init__(self):
        super().__init__('motion_gateway')
        self.declare_parameter('command_topic', '/cmd_vel')
        self.declare_parameter(
            'controller_command_topic', '/diff_controller/cmd_vel_unstamped'
        )
        self.declare_parameter('controller_odom_topic', '/diff_controller/odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('command_timeout_s', 0.5)
        self.declare_parameter('watchdog_rate_hz', 20.0)
        self.declare_parameter('max_linear_m_s', 0.1)
        self.declare_parameter('max_angular_rad_s', 0.3)

        command_topic = self.get_parameter('command_topic').value
        controller_command_topic = self.get_parameter(
            'controller_command_topic'
        ).value
        controller_odom_topic = self.get_parameter('controller_odom_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        timeout = self.get_parameter('command_timeout_s').value
        watchdog_rate = self.get_parameter('watchdog_rate_hz').value
        self._safety = MotionSafety(
            timeout,
            self.get_parameter('max_linear_m_s').value,
            self.get_parameter('max_angular_rad_s').value,
        )

        command_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._command_publisher = self.create_publisher(
            Twist, controller_command_topic, command_qos
        )
        self._odom_publisher = self.create_publisher(Odometry, odom_topic, 10)
        self.create_subscription(Twist, command_topic, self._on_command, command_qos)
        self.create_subscription(
            Odometry, controller_odom_topic, self._odom_publisher.publish, 10
        )
        self.create_timer(1.0 / watchdog_rate, self._on_watchdog)
        self.get_logger().info(
            f'contrato ativo: {command_topic} -> {controller_command_topic}; '
            f'{controller_odom_topic} -> {odom_topic}; timeout={timeout:.3f}s'
        )

    def _now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _publish(self, command):
        message = Twist()
        message.linear.x = command.linear_x
        message.angular.z = command.angular_z
        self._command_publisher.publish(message)

    def _on_command(self, message):
        values = (
            message.linear.x,
            message.linear.y,
            message.linear.z,
            message.angular.x,
            message.angular.y,
            message.angular.z,
        )
        unsupported = values[1:5]
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error('comando nao finito recusado; enviando parada')
            self._publish(self._safety.stop())
            return
        if any(abs(value) > 1e-9 for value in unsupported):
            self.get_logger().error(
                'comando nao diferencial recusado; use somente linear.x e angular.z'
            )
            self._publish(self._safety.stop())
            return
        command = self._safety.accept(
            self._now_s(), message.linear.x, message.angular.z
        )
        self._publish(command)

    def _on_watchdog(self):
        command = self._safety.watchdog(self._now_s())
        if command is not None:
            self.get_logger().warning('timeout de /cmd_vel; enviando parada')
            self._publish(command)

    def stop(self):
        """Publica uma parada explicita antes do encerramento normal."""
        self._publish(self._safety.stop())


def main(args=None):
    """Executa o gateway ate o encerramento do ROS."""
    rclpy.init(args=args)
    node = MotionGateway()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
