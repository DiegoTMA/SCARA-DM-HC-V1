import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point

class ScaraPickAndPlace(Node):
    def __init__(self):
        super().__init__('scara_pick_and_place')
        self.target_pub = self.create_publisher(Point, '/scara_target', 10)

        self.z_high = 0.08
        self.z_low  = 0.02
        self.pick_xy = (0.18, 0.14)
        self.place_xy = (0.20, -0.12)

        self.waypoints = [
            (self.pick_xy[0], self.pick_xy[1], self.z_high, "1. PRE-PICK (APROXIMACION)", 2.5),
            (self.pick_xy[0], self.pick_xy[1], self.z_low,  "2. PICK (BAJAR Z)", 2.0),
            (self.pick_xy[0], self.pick_xy[1], self.z_low,  "3. TOMANDO OBJETO...", 1.0),
            (self.pick_xy[0], self.pick_xy[1], self.z_high, "4. RETRACCION (SUBIR Z)", 2.0),
            (self.place_xy[0], self.place_xy[1], self.z_high, "5. PRE-PLACE (TRANSFERENCIA)", 2.8),
            (self.place_xy[0], self.place_xy[1], self.z_low,  "6. PLACE (DEPOSITAR)", 2.0),
            (self.place_xy[0], self.place_xy[1], self.z_low,  "7. SOLTANDO OBJETO...", 1.0),
            (self.place_xy[0], self.place_xy[1], self.z_high, "8. RETORNO (SUBIR Z)", 2.0),
        ]

        self.current_idx = 0
        self.timer = self.create_timer(1.0, self.step_sequence)
        self.get_logger().info("Nodo Pick and Place listo.")

    def step_sequence(self):
        self.timer.cancel()
        x, y, z, label, wait_time = self.waypoints[self.current_idx]

        msg = Point()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)

        self.target_pub.publish(msg)
        self.get_logger().info(f"[{label}] -> Target: X={x:.2f}, Y={y:.2f}, Z={z:.2f}")

        self.current_idx = (self.current_idx + 1) % len(self.waypoints)
        self.timer = self.create_timer(wait_time, self.step_sequence)

def main(args=None):
    rclpy.init(args=args)
    node = ScaraPickAndPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
