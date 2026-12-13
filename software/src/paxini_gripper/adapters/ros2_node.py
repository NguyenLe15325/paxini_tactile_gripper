"""Optional thin ROS 2 bridge node (only imports rclpy when launched under ROS 2).

Publishes:
  - /joint_states          (sensor_msgs/JointState) for RViz / TF / MoveIt
  - /gripper/tactile/left  (geometry_msgs/WrenchStamped) in left_tactile_frame
  - /gripper/tactile/right (geometry_msgs/WrenchStamped) in right_tactile_frame

Subscribes:
  - /gripper/cmd_width_mm     (std_msgs/Float64)
  - /gripper/cmd_fingers_deg  (std_msgs/Float64MultiArray: [left_deg, right_deg])
"""

from __future__ import annotations

from paxini_gripper.config import load_config
from paxini_gripper.controller import GripperController


def run_ros2_node(config_path: str | None = None, mock: bool = False, publish_hz: float = 50.0) -> None:
    try:
        import rclpy
        from geometry_msgs.msg import WrenchStamped
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64, Float64MultiArray
    except ImportError as exc:
        raise RuntimeError(
            "ROS 2 Python packages (rclpy, sensor_msgs, geometry_msgs, std_msgs) are not available "
            "in this environment. Source your ROS 2 setup script first."
        ) from exc

    cfg = load_config(config_path)

    class PaxiniGripperROS2Node(Node):
        def __init__(self, ctrl: GripperController) -> None:
            super().__init__("paxini_tactile_gripper")
            self.ctrl = ctrl
            self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
            self.pub_left = self.create_publisher(WrenchStamped, "/gripper/tactile/left", 10)
            self.pub_right = self.create_publisher(WrenchStamped, "/gripper/tactile/right", 10)

            self.create_subscription(Float64, "/gripper/cmd_width_mm", self._on_width, 10)
            self.create_subscription(Float64MultiArray, "/gripper/cmd_fingers_deg", self._on_fingers, 10)
            self.create_timer(1.0 / max(publish_hz, 1.0), self._on_timer)

        def _on_width(self, msg: Float64) -> None:
            self.ctrl.set_width(float(msg.data))

        def _on_fingers(self, msg: Float64MultiArray) -> None:
            if len(msg.data) >= 2:
                self.ctrl.set_finger_angles(float(msg.data[0]), float(msg.data[1]))

        def _on_timer(self) -> None:
            st = self.ctrl.get_state()
            stamp = self.get_clock().now().to_msg()

            js = JointState()
            js.header.stamp = stamp
            js.name = [
                "left_slider_joint",
                "right_slider_joint",
                "left_finger_joint",
                "right_finger_joint",
            ]
            js.position = [st.slide_m, st.slide_m, st.left_finger_rad, st.right_finger_rad]
            self.pub_js.publish(js)

            for pub, frame_id, tf in [
                (self.pub_left, "left_tactile_frame", st.tactile.left),
                (self.pub_right, "right_tactile_frame", st.tactile.right),
            ]:
                w = WrenchStamped()
                w.header.stamp = stamp
                w.header.frame_id = frame_id
                w.wrench.force.x = tf.fx
                w.wrench.force.y = tf.fy
                w.wrench.force.z = tf.fz
                w.wrench.torque.x = tf.tx
                w.wrench.torque.y = tf.ty
                w.wrench.torque.z = tf.tz
                pub.publish(w)

    rclpy.init()
    with GripperController(cfg, mock=mock) as ctrl:
        node = PaxiniGripperROS2Node(ctrl)
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()
