"""Cliente ROS 2 de Pick & Place para sac_hardware_bridge (usa /scara_target_joints y /scara_gripper)."""
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node


class PickPlaceROS2(Node):
    def __init__(self):
        super().__init__("pick_place_ros2")
        self.declare_parameter("seconds_per_step", 6.0)
        period = float(self.get_parameter("seconds_per_step").value)

        self.target_pub = self.create_publisher(Point, "/scara_target_joints", 10)
        self.gripper_pub = self.create_publisher(Point, "/scara_gripper", 10)

        # Secuencia Pick & Place: (nombre, S_deg, E_deg, Z_mm, W_deg, C_percent)
        self.steps = [
            ("1. Home (Arriba Centro)",       0.0,   0.0, 120.0, 90.0,  0.0),
            ("2. Pre-Pick (Arriba Izq)",     45.0,  40.0, 120.0, 90.0,  0.0),
            ("3. Pick (Bajar Z + Cerrar)",   45.0,  40.0,  35.0, 90.0, 65.0),
            ("4. Post-Pick (Subir Z)",       45.0,  40.0, 120.0, 90.0, 65.0),
            ("5. Pre-Place (Arriba Der)",   -45.0, -40.0, 120.0, 90.0, 65.0),
            ("6. Place (Bajar Z + Soltar)", -45.0, -40.0,  35.0, 90.0,  0.0),
            ("7. Post-Place (Subir Z)",     -45.0, -40.0, 120.0, 90.0,  0.0),
            ("8. Home (Fin Ciclo)",           0.0,   0.0, 120.0, 90.0,  0.0),
        ]
        self.idx = 0
        self.timer = self.create_timer(period, self._send_next)
        self.get_logger().info(
            f"Secuencia Pick & Place ROS 2 iniciada ({period:.1f} s por paso)."
        )

    def _send_next(self):
        name, s, e, z, w, c = self.steps[self.idx]
        self.target_pub.publish(Point(x=s, y=e, z=z))
        self.gripper_pub.publish(Point(x=w, y=c))
        self.get_logger().info(
            f"[{self.idx + 1}/{len(self.steps)}] {name} -> S={s:.1f} E={e:.1f} Z={z:.1f}mm | W={w:.0f} C={c:.0f}%"
        )
        self.idx = (self.idx + 1) % len(self.steps)


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceROS2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
