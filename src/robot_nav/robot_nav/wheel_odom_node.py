# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""``wheel_odom`` node: publishes ``odom -> base_link`` TF and ``/odom`` from wheel encoders.

Drop-in wheel-odometry alternative to ``ground_truth_odom``: consumes
``/joint_states`` wheel positions and message stamps (which follow ``/clock``
under ``use_sim_time``) and never queries simulator body poses. Publishes on
``odom -> base_link`` (REP-105 inversion D29 kept consistent with the rest of
``robot_nav``).
"""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from robot_nav.odom_dead_reckoning import (
    DeadReckoner,
    odom_quaternion_xyzw,
    WHEEL_JOINT_NAMES,
)
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

__all__ = ['ODOM_TOPIC', 'WheelOdomNode', 'main']

ODOM_TOPIC = '/odom'
ODOM_FRAME = 'odom'
BASE_FRAME = 'base_link'


class WheelOdomNode(Node):
    """Integrate measured wheel joint positions into odometry TF and topic."""

    def __init__(self, **node_kwargs) -> None:
        """Declare parameters, create odometry publisher and joint subscription.

        ``**node_kwargs`` forwards ``context`` / ``parameter_overrides`` to
        ``rclpy.Node`` so graph-free tests can inject isolated contexts.
        """
        super().__init__('wheel_odom', **node_kwargs)
        self.declare_parameter('odom_frame', ODOM_FRAME)
        self.declare_parameter('base_frame', BASE_FRAME)
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('odom_topic', ODOM_TOPIC)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('max_dt_s', 0.5)
        self.declare_parameter('max_wheel_dq_rad', 25.0)
        self.declare_parameter('max_wheel_dq_rate_rad_s', 0.0)
        # Subscriber-side buffer depth for /joint_states. Default 20 messages
        # (= 0.4 s at 50 Hz) overflowed during multi-worker CI CPU stalls, dropping
        # samples and producing dt > max_dt_s re-anchor gaps that discarded whole
        # turn intervals (~45 deg yaw loss seen on CI runs 52460061447 and
        # 52477505146). 1000 samples (~20 s at 50 Hz) absorb executor bursts
        # without dropping encoder increments; same default QoS reliability.
        self.declare_parameter('joint_state_queue_depth', 1000)

        odom_frame = str(self.get_parameter('odom_frame').value)
        base_frame = str(self.get_parameter('base_frame').value)
        joint_topic = str(self.get_parameter('joint_state_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        self._odom_frame = odom_frame
        self._base_frame = base_frame
        self._publish_tf = bool(self.get_parameter('publish_tf').value)

        self._reckoner = DeadReckoner(
            max_dt_s=float(self.get_parameter('max_dt_s').value),
            max_wheel_dq_rad=float(self.get_parameter('max_wheel_dq_rad').value),
            max_wheel_dq_rate_rad_s=float(
                self.get_parameter('max_wheel_dq_rate_rad_s').value))

        queue_depth = max(
            1, int(self.get_parameter('joint_state_queue_depth').value))
        self._joint_state_queue_depth = queue_depth
        self._last_reanchor_count = 0
        self._prev_in_stamp_s = None
        self._pub = self.create_publisher(Odometry, odom_topic, 10)
        self._tf = TransformBroadcaster(self)
        self.create_subscription(
            JointState, joint_topic, self._on_joint_states,
            QoSProfile(depth=queue_depth))

        self.get_logger().info(
            f'wheel_odom up: wheels {list(WHEEL_JOINT_NAMES)} -> {odom_topic}, '
            f'{odom_frame} -> {base_frame}')

    def _on_joint_states(self, msg) -> None:
        values = dict(zip(msg.name, msg.position))
        if any(name not in values for name in WHEEL_JOINT_NAMES):
            return
        q = [values[name] for name in WHEEL_JOINT_NAMES]
        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if stamp_s == 0.0:
            stamp_s = self.get_clock().now().nanoseconds * 1e-9

        prev_x, prev_y, prev_yaw = (
            self._reckoner.x, self._reckoner.y, self._reckoner.yaw)
        prev_in_stamp = self._prev_in_stamp_s
        self._prev_in_stamp_s = stamp_s
        x, y, yaw = self._reckoner.step(q, stamp_s)
        rc = int(getattr(self._reckoner, 'reanchor_count', 0))
        if rc > self._last_reanchor_count:
            gap_dt = (stamp_s - prev_in_stamp
                      if prev_in_stamp is not None else 0.0)
            self.get_logger().warning(
                f'wheel_odom re-anchored {rc - self._last_reanchor_count} '
                f'time(s) (sample dt={gap_dt:.3f}s): interval not integrated')
            self._last_reanchor_count = rc
        # Estimate published body velocity from pose step on actual dt
        stamp_prev = getattr(self, '_last_pub_stamp', stamp_s)
        dt_pub = stamp_s - stamp_prev
        vx = vy = wz = 0.0
        if dt_pub > 1e-4:
            c, s = math.cos(yaw), math.sin(yaw)
            vx = (c * (x - prev_x) + s * (y - prev_y)) / dt_pub
            vy = (-s * (x - prev_x) + c * (y - prev_y)) / dt_pub
            dyaw = yaw - prev_yaw
            dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
            wz = dyaw / dt_pub
        self._last_pub_stamp = stamp_s

        q_xyzw = odom_quaternion_xyzw(yaw)
        stamp_msg = msg.header.stamp

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp_msg
        tf_msg.header.frame_id = self._odom_frame
        tf_msg.child_frame_id = self._base_frame
        tf_msg.transform.translation.x = float(x)
        tf_msg.transform.translation.y = float(y)
        tf_msg.transform.translation.z = 0.0
        (tf_msg.transform.rotation.x, tf_msg.transform.rotation.y,
         tf_msg.transform.rotation.z, tf_msg.transform.rotation.w) = q_xyzw
        if getattr(self, '_publish_tf', True):
            self._tf.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp = stamp_msg
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.position.z = 0.0
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q_xyzw
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.angular.z = float(wz)
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.02
        # Non-zero twist covariances on fused axes (zero twist covariance
        # would be overridden/warned on by robot_localization).
        odom.twist.covariance[0] = 0.02
        odom.twist.covariance[7] = 0.02
        odom.twist.covariance[35] = 0.03
        self._pub.publish(odom)


def main(args=None) -> None:
    """Run the wheel odometry node."""
    rclpy.init(args=args)
    node = WheelOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
