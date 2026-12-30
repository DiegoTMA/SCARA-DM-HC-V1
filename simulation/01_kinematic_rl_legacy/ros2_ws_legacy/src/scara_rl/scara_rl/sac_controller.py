import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker
import numpy as np
import os
from stable_baselines3 import SAC
from scara_rl.scara_kinematics import ScaraKinematics

class ScaraSACController(Node):
    def __init__(self):
        super().__init__('scara_sac_controller')
        self.kin = ScaraKinematics()

        model_path = os.path.expanduser("~/ros2_ws/src/scara_rl/scara_rl/sac_scara_model_100k.zip")
        self.get_logger().info(f"Cargando SAC desde: {model_path}")
        self.model = SAC.load(model_path, device="cpu")

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.marker_pub = self.create_publisher(Marker, '/target_marker', 10)
        self.target_sub = self.create_subscription(Point, '/scara_target', self.target_callback, 10)

        # Estado inicial articular: [theta1, theta2, z]
        self.current_state = np.array([0.0, 0.0, 0.0], dtype=np.float32)
        
        # Objetivo cartesiano actual
        self.target = np.array([0.20, 0.10, 0.05], dtype=np.float32)

        # Nombres de las articulaciones del URDF
        self.joint_names = ['joint_1', 'joint_2', 'joint_z']

        self.timer = self.create_timer(1.0 / 30.0, self.control_loop)
        self.log_timer = self.create_timer(1.0, self.print_status)
        self.get_logger().info("Controlador SAC activo a 30 Hz.")

    def target_callback(self, msg):
        self.target = np.array([msg.x, msg.y, msg.z], dtype=np.float32)
        self.get_logger().info(f"--> [NUEVO TARGET] X={msg.x:.3f}, Y={msg.y:.3f}, Z={msg.z:.3f}")

    def print_status(self):
        ee_pos = self.kin.forward_kinematics(*self.current_state)
        dist = np.linalg.norm(self.target - ee_pos)
        self.get_logger().info(f"Distancia: {dist*100:.1f} cm | EE: {np.round(ee_pos, 3)} | Target: {np.round(self.target, 3)}")

    def control_loop(self):
        ee_pos = self.kin.forward_kinematics(*self.current_state)
        error = self.target - ee_pos
        dist = np.linalg.norm(error)

        if dist > 0.006:
            obs = np.concatenate([self.current_state, error]).astype(np.float32)
            action, _ = self.model.predict(obs, deterministic=True)
            
            # Aplicar paso de control
            self.current_state += action * 1.0

            # Límites articulares
            self.current_state[0] = np.clip(self.current_state[0], -2.6, 2.6)
            self.current_state[1] = np.clip(self.current_state[1], -2.6, 2.6)
            self.current_state[2] = np.clip(self.current_state[2], 0.0, 0.10)

        # Publicar JointState para RViz
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [float(self.current_state[0]), float(self.current_state[1]), float(self.current_state[2])]
        self.joint_pub.publish(msg)

        # Publicar Marker de RViz
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(self.target[0])
        marker.pose.position.y = float(self.target[1])
        marker.pose.position.z = float(self.target[2])
        marker.scale.x = 0.025
        marker.scale.y = 0.025
        marker.scale.z = 0.025
        marker.color.a = 0.85
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        self.marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = ScaraSACController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
