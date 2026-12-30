"""Nodo ROS 2 para probar puntos aleatorios seguros con sac_hardware_bridge.

Filtra cada punto aleatorio con el escudo anticolision del pilar (is_safe_pose)
y verifica que no intente cruzar directamente a traves del pilar desde el punto anterior.
"""
import math
import random
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node

# Geometria del pilar central (SR-Code-V6.5/Web-V6.5/js/main.js)
L1_MM, L2_MM = 180.0, 180.0
ARM_WIDTH_MM, ARM_WIDTH_END_MM = 95.0, 95.0
P_WIDTH_MM, P_LENGTH_MM, P_OFFSET_Y_MM = 130.0, 120.0, -55.0
COLLISION_WRIST_RADIUS_MM = 35.0


def _pillar_box():
    w, h, y = P_WIDTH_MM, P_LENGTH_MM, P_OFFSET_Y_MM
    return [(-w / 2.0, y), (w / 2.0, y), (w / 2.0, y - h), (-w / 2.0, y - h)]


def _tapered_poly(x1, y1, x2, y2, w1, w2):
    a = math.atan2(y2 - y1, x2 - x1)
    sa, ca = math.sin(a), math.cos(a)
    dx1, dy1 = sa * w1 / 2.0, ca * w1 / 2.0
    dx2, dy2 = sa * w2 / 2.0, ca * w2 / 2.0
    return [(x1 - dx1, y1 + dy1), (x1 + dx1, y1 - dy1), (x2 + dx2, y2 - dy2), (x2 - dx2, y2 + dy2)]


def _check_poly(poly, box):
    for pts in (poly, box):
        n = len(pts)
        for i in range(n):
            p1, p2 = pts[i], pts[(i + 1) % n]
            nx, ny = p2[1] - p1[1], p1[0] - p2[0]
            pa = [nx * p[0] + ny * p[1] for p in poly]
            pb = [nx * p[0] + ny * p[1] for p in box]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _check_circ(cx, cy, r):
    cxc = max(-P_WIDTH_MM / 2.0, min(cx, P_WIDTH_MM / 2.0))
    cyc = max(P_OFFSET_Y_MM - P_LENGTH_MM, min(cy, P_OFFSET_Y_MM))
    return ((cx - cxc) ** 2 + (cy - cyc) ** 2) < (r ** 2)


def is_safe_pose(s_deg: float, e_deg: float) -> bool:
    rs, re = math.radians(-s_deg + 90.0), math.radians(-e_deg)
    x1, y1 = L1_MM * math.cos(rs), L1_MM * math.sin(rs)
    x2, y2 = x1 + L2_MM * math.cos(rs + re), y1 + L2_MM * math.sin(rs + re)
    pillar = _pillar_box()
    if _check_poly(_tapered_poly(0.0, 0.0, x1, y1, ARM_WIDTH_MM, ARM_WIDTH_MM), pillar):
        return False
    if _check_poly(_tapered_poly(x1, y1, x2, y2, ARM_WIDTH_MM, ARM_WIDTH_END_MM), pillar):
        return False
    if _check_circ(x2, y2, COLLISION_WRIST_RADIUS_MM):
        return False
    return True


def _is_path_safe(s0: float, e0: float, s1: float, e1: float, steps: int = 30) -> bool:
    for i in range(1, steps + 1):
        t = i / steps
        if not is_safe_pose(s0 + (s1 - s0) * t, e0 + (e1 - e0) * t):
            return False
    return True


class RandomTargetsROS2(Node):
    def __init__(self):
        super().__init__("random_targets_ros2")

        # Rangos seguros por defecto (ajustables por parametro ROS 2)
        self.declare_parameter("seconds_per_target", 8.0)
        self.declare_parameter("max_targets", 0)  # 0 = continuo hasta Ctrl+C
        self.declare_parameter("seed", -1)        # -1 = aleatorio real
        self.declare_parameter("s_min", -75.0)
        self.declare_parameter("s_max", 75.0)
        self.declare_parameter("e_min", -120.0)
        self.declare_parameter("e_max", 120.0)
        self.declare_parameter("z_min", 35.0)
        self.declare_parameter("z_max", 150.0)
        self.declare_parameter("min_jump_deg", 20.0)

        self.period = float(self.get_parameter("seconds_per_target").value)
        self.max_targets = int(self.get_parameter("max_targets").value)
        seed = int(self.get_parameter("seed").value)
        self.rng = random.Random(None if seed < 0 else seed)

        self.s_min = float(self.get_parameter("s_min").value)
        self.s_max = float(self.get_parameter("s_max").value)
        self.e_min = float(self.get_parameter("e_min").value)
        self.e_max = float(self.get_parameter("e_max").value)
        self.z_min = float(self.get_parameter("z_min").value)
        self.z_max = float(self.get_parameter("z_max").value)
        self.min_jump_deg = float(self.get_parameter("min_jump_deg").value)

        self.pub = self.create_publisher(Point, "/scara_target_joints", 10)
        self.prev_s = 0.0
        self.prev_e = 0.0
        self.count = 0
        self.finished = False

        self.get_logger().info(
            f"Generador de puntos aleatorios SEGUROS activo cada {self.period:.1f}s "
            f"(S:[{self.s_min:.0f},{self.s_max:.0f}] E:[{self.e_min:.0f},{self.e_max:.0f}] "
            f"Z:[{self.z_min:.0f},{self.z_max:.0f}] mm)."
        )
        # Enviar el primer punto tras 1 segundo y luego cada self.period
        self.first_timer = self.create_timer(1.0, self._start_periodic)

    def _start_periodic(self):
        self.first_timer.cancel()
        self._send_next()
        self.timer = self.create_timer(self.period, self._send_next)

    def _sample_safe_target(self):
        for _ in range(500):
            s = self.rng.uniform(self.s_min, self.s_max)
            e = self.rng.uniform(self.e_min, self.e_max)
            z = self.rng.uniform(self.z_min, self.z_max)
            if abs(s - self.prev_s) + abs(e - self.prev_e) < self.min_jump_deg:
                continue
            if not is_safe_pose(s, e):
                continue
            if not _is_path_safe(self.prev_s, self.prev_e, s, e):
                continue
            return s, e, z
        # Respaldo seguro si los rangos fueran muy estrechos
        return 0.0, 0.0, 100.0

    def _send_next(self):
        if self.finished:
            return

        if self.max_targets > 0 and self.count >= self.max_targets:
            self.finished = True
            self.pub.publish(Point(x=0.0, y=0.0, z=100.0))
            self.get_logger().info(
                f"Completados {self.count} puntos aleatorios. Volviendo a Home (S=0, E=0, Z=100mm)."
            )
            return

        s, e, z = self._sample_safe_target()
        self.count += 1
        self.prev_s, self.prev_e = s, e
        self.pub.publish(Point(x=s, y=e, z=z))
        label = f"{self.count}/{self.max_targets}" if self.max_targets > 0 else f"#{self.count}"
        self.get_logger().info(
            f"[ALEATORIO {label}] S={s:+6.1f} deg | E={e:+6.1f} deg | Z={z:5.1f} mm (seguro)"
        )


def main(args=None):
    rclpy.init(args=args)
    node = RandomTargetsROS2()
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
