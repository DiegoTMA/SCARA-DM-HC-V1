"""ROS 2 Humble bridge: MuJoCo-trained SAC (22 obs) -> SR-Code-V6.5 Arduino Mega + RAMPS 1.5.

Caracteristicas de seguridad:
1. Arranca en modo simulacion (enable_hardware:=false) por defecto.
2. Verifica compatibilidad SHA256 entre mejor.zip y scara_env.py.
3. Escudo anticolision contra el pilar central portado de SR-Code-V6.5 (is_safe).
4. En hardware usa modo no bloqueante X2 (INDEPENDENT) y factor de velocidad reducido (F0.25 por defecto).
5. Parada de emergencia ('D') en /scara_estop o al cerrar con Ctrl+C.
"""
import json
import math
import os
import socket
import struct
import sys
import threading
import time
from pathlib import Path

# Priorizar el venv de MuJoCo/SB3 sin perder los paquetes de ROS 2 Humble (/opt/ros/humble)
VENV_SITE = "/home/hanso/scara_mujoco/.venv/lib/python3.10/site-packages"
ENV_DIR = "/mnt/c/Users/hanso/.gemini/antigravity/scratch/scara_sac_limites_v65"
for _p in (ENV_DIR, VENV_SITE):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState
from stable_baselines3 import SAC
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker

from evaluar_sac import check_compatibility
from scara_env import ScaraReachEnv

DEFAULT_MODEL = (
    "/mnt/c/Users/hanso/Desktop/archivos scara entrenamiento/"
    "largo_20261119_222129_755182/mejor.zip"
)


# --- Escudo anticolision con el pilar (portado de SR-Code-V6.5/Web-V6.5/js/main.js) ---
L1_MM = 180.0
L2_MM = 180.0
ARM_WIDTH_MM = 95.0
ARM_WIDTH_END_MM = 95.0
P_WIDTH_MM = 130.0
P_LENGTH_MM = 120.0
P_OFFSET_Y_MM = -55.0
COLLISION_WRIST_RADIUS_MM = 35.0


def _pillar_box():
    w, h, y = P_WIDTH_MM, P_LENGTH_MM, P_OFFSET_Y_MM
    return [(-w / 2.0, y), (w / 2.0, y), (w / 2.0, y - h), (-w / 2.0, y - h)]


def _tapered_poly(x1, y1, x2, y2, w1, w2):
    a = math.atan2(y2 - y1, x2 - x1)
    sa, ca = math.sin(a), math.cos(a)
    dx1, dy1 = sa * w1 / 2.0, ca * w1 / 2.0
    dx2, dy2 = sa * w2 / 2.0, ca * w2 / 2.0
    return [
        (x1 - dx1, y1 + dy1),
        (x1 + dx1, y1 - dy1),
        (x2 + dx2, y2 - dy2),
        (x2 - dx2, y2 + dy2),
    ]


def _check_poly(poly, box):
    for pts in (poly, box):
        n_pts = len(pts)
        for i in range(n_pts):
            p1 = pts[i]
            p2 = pts[(i + 1) % n_pts]
            nx, ny = p2[1] - p1[1], p1[0] - p2[0]
            projs_a = [nx * p[0] + ny * p[1] for p in poly]
            projs_b = [nx * p[0] + ny * p[1] for p in box]
            if max(projs_a) < min(projs_b) or max(projs_b) < min(projs_a):
                return False
    return True


def _check_circ(cx, cy, r):
    min_x, max_x = -P_WIDTH_MM / 2.0, P_WIDTH_MM / 2.0
    min_y, max_y = P_OFFSET_Y_MM - P_LENGTH_MM, P_OFFSET_Y_MM
    cxc = max(min_x, min(cx, max_x))
    cyc = max(min_y, min(cy, max_y))
    return ((cx - cxc) ** 2 + (cy - cyc) ** 2) < (r ** 2)


def is_safe_pose(s_deg: float, e_deg: float) -> bool:
    """Devuelve True si los brazos y la muneca NO colisionan con el pilar central."""
    rs = math.radians(-s_deg + 90.0)
    re = math.radians(-e_deg)
    x1 = L1_MM * math.cos(rs)
    y1 = L1_MM * math.sin(rs)
    x2 = x1 + L2_MM * math.cos(rs + re)
    y2 = y1 + L2_MM * math.sin(rs + re)
    pillar = _pillar_box()
    if _check_poly(_tapered_poly(0.0, 0.0, x1, y1, ARM_WIDTH_MM, ARM_WIDTH_MM), pillar):
        return False
    if _check_poly(_tapered_poly(x1, y1, x2, y2, ARM_WIDTH_MM, ARM_WIDTH_END_MM), pillar):
        return False
    if _check_circ(x2, y2, COLLISION_WRIST_RADIUS_MM):
        return False
    return True


def detect_windows_host_ip() -> str:
    """Detecta la IP del host Windows desde /proc/net/route en WSL2."""
    try:
        with open("/proc/net/route", "r", encoding="utf-8") as fh:
            for line in fh.readlines()[1:]:
                fields = line.strip().split()
                if len(fields) >= 3 and fields[1] == "00000000":
                    gw = int(fields[2], 16)
                    return socket.inet_ntoa(struct.pack("<L", gw))
    except OSError:
        pass
    return "127.0.0.1"


class HardwareLink:
    """Enlace unificado hacia SR-Code-V6.5: soporta TCP (puente Windows) o puerto Serial directo."""

    def __init__(self, url: str, baud: int, logger):
        self.url = url
        self.baud = baud
        self.logger = logger
        self.sock = None
        self.ser = None
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.connected = False

    def connect(self):
        if self.url.startswith("tcp://"):
            host_port = self.url[len("tcp://"):]
            host, port_s = host_port.rsplit(":", 1)
            port = int(port_s)
            candidates = [host] if host != "auto" else [detect_windows_host_ip(), "127.0.0.1"]
            last_err = None
            for cand in candidates:
                try:
                    self.logger.info(f"Conectando puente TCP a {cand}:{port}...")
                    s = socket.create_connection((cand, port), timeout=3.0)
                    s.settimeout(0.2)
                    self.sock = s
                    self.connected = True
                    self.logger.info(f"Conectado a puente Serial Windows en {cand}:{port}.")
                    break
                except OSError as exc:
                    last_err = exc
            if not self.connected:
                raise ConnectionError(f"No se pudo conectar al puente TCP ({candidates}:{port}): {last_err}")
        else:
            import serial
            self.logger.info(f"Abriendo puerto Serial {self.url} a {self.baud} baudios...")
            self.ser = serial.Serial(self.url, self.baud, timeout=0.1)
            time.sleep(2.0)
            self.connected = True
            self.logger.info(f"Conectado a Serial {self.url}.")

        threading.Thread(target=self._rx_loop, daemon=True).start()

    def _rx_loop(self):
        buf = b""
        while not self.stop_event.is_set() and self.connected:
            try:
                if self.sock is not None:
                    try:
                        chunk = self.sock.recv(1024)
                    except socket.timeout:
                        continue
                    if not chunk:
                        self.logger.warning("Puente TCP cerrado remotamente.")
                        self.connected = False
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        txt = line.decode("utf-8", errors="ignore").strip()
                        if txt:
                            self.logger.info(f"[Arduino] {txt}")
                elif self.ser is not None:
                    raw = self.ser.readline()
                    if raw:
                        txt = raw.decode("utf-8", errors="ignore").strip()
                        if txt:
                            self.logger.info(f"[Arduino] {txt}")
            except Exception as exc:
                self.logger.warning(f"Error leyendo respuesta hardware: {exc}")
                time.sleep(0.2)

    def send_line(self, cmd: str):
        if not self.connected:
            return
        payload = (cmd.strip() + "\n").encode("utf-8")
        with self.lock:
            try:
                if self.sock is not None:
                    self.sock.sendall(payload)
                elif self.ser is not None:
                    self.ser.write(payload)
            except Exception as exc:
                self.logger.error(f"Error enviando '{cmd}': {exc}")
                self.connected = False

    def close(self):
        self.stop_event.set()
        if self.connected:
            self.send_line("D")
            time.sleep(0.05)
        self.connected = False
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass


class ScaraSACHardwareBridge(Node):
    def __init__(self):
        super().__init__("sac_hardware_bridge")

        self.declare_parameter("model_path", DEFAULT_MODEL)
        self.declare_parameter("enable_hardware", False)
        self.declare_parameter("serial_url", "tcp://auto:9999")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("speed_factor", 0.25)
        self.declare_parameter("serial_hz", 10.0)
        self.declare_parameter("render_mujoco", False)
        self.declare_parameter("invert_s", False)
        # En scara_sac.xml joint_2 tiene axis="0 0 1" (CCW), opuesto a SR-Code-V6.5 (CW).
        self.declare_parameter("invert_e", True)
        self.declare_parameter("invert_z", False)
        self.declare_parameter("auto_home", False)
        self.declare_parameter("arrival_latch", True)
        self.declare_parameter("arrival_tol_mm", 5.0)
        self.declare_parameter("arrival_speed_mm_s", 25.0)
        self.declare_parameter("arrival_hold_steps", 2)

        model_path = Path(self.get_parameter("model_path").value).resolve()
        self.enable_hardware = bool(self.get_parameter("enable_hardware").value)
        serial_url = str(self.get_parameter("serial_url").value)
        baudrate = int(self.get_parameter("baudrate").value)
        self.speed_factor = float(self.get_parameter("speed_factor").value)
        self.serial_period = 1.0 / max(1.0, float(self.get_parameter("serial_hz").value))
        render_mujoco = bool(self.get_parameter("render_mujoco").value)
        self.invert_s = bool(self.get_parameter("invert_s").value)
        self.invert_e = bool(self.get_parameter("invert_e").value)
        self.invert_z = bool(self.get_parameter("invert_z").value)
        auto_home = bool(self.get_parameter("auto_home").value)
        self.arrival_latch = bool(self.get_parameter("arrival_latch").value)
        self.arrival_tol_mm = float(self.get_parameter("arrival_tol_mm").value)
        self.arrival_speed_mm_s = float(self.get_parameter("arrival_speed_mm_s").value)
        self.arrival_hold_steps = max(1, int(self.get_parameter("arrival_hold_steps").value))

        self.get_logger().info(f"Verificando compatibilidad y cargando SAC: {model_path}")
        check_compatibility(model_path.parent)
        self.policy = SAC.load(str(model_path), device="cpu")
        self.env = ScaraReachEnv(render_mode="human" if render_mujoco else None)

        # Postura inicial = postura exacta tras Homing (G) en SR-Code-V6.5: S=0 deg, E=0 deg, Z=100 mm
        self.home_q = np.array([0.0, 0.0, 0.100], dtype=float) * self.env.scale
        home_xyz = self.env.tcp_at_q(self.home_q)
        self.obs, _ = self.env.reset(
            seed=100000, options={"start_q": self.home_q, "goal_xyz": home_xyz}
        )
        self.active_target = False  # No se mueve hasta recibir un objetivo explicito
        self.arrived = False
        self.arrival_count = 0
        self.estop = False
        self.last_tx_time = 0.0
        self.last_tx_cmd = None
        self.pillar_blocked_warned = False

        # Enlace hardware (solo si enable_hardware:=true)
        self.hw = None
        if self.enable_hardware:
            self.hw = HardwareLink(serial_url, baudrate, self.get_logger())
            self.hw.connect()
            self.hw.send_line("X2")  # Modo INDEPENDENT (no bloqueante para control continuo)
            self.hw.send_line(f"F{self.speed_factor:.2f}")
            if auto_home:
                self.get_logger().warn("auto_home:=true -> enviando Homing (G) al Arduino...")
                self.hw.send_line("G")
            else:
                self.get_logger().info(
                    "Hardware listo (modo X2). Si aun no hiciste Homing, publica 'G' en /scara_command."
                )
        else:
            self.get_logger().info(
                "Modo DRY-RUN activo (enable_hardware:=false). Solo simulacion MuJoCo + RViz."
            )

        # Publicadores
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.marker_pub = self.create_publisher(Marker, "/target_marker", 10)
        self.status_pub = self.create_publisher(String, "/scara_status", 10)

        # Suscriptores
        self.create_subscription(Point, "/scara_target", self._on_target_xyz, 10)
        self.create_subscription(Point, "/scara_target_joints", self._on_target_joints, 10)
        self.create_subscription(Point, "/scara_gripper", self._on_gripper, 10)
        self.create_subscription(Bool, "/scara_estop", self._on_estop, 10)
        self.create_subscription(String, "/scara_command", self._on_raw_cmd, 10)

        # Lazos de control (25 Hz igual que entrenamiento) y estado (2 Hz)
        self.create_timer(self.env.dt, self._control_step)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info("Nodo sac_hardware_bridge activo a 25 Hz.")

    def _set_goal_xyz(self, xyz: np.ndarray, label: str):
        self.env.goal = np.asarray(xyz, dtype=float).copy()
        self.env.data.mocap_pos[self.env.marker] = self.env.goal
        self.env.held = 0
        self.env.steps = 0
        self.env.done = False
        mujoco.mj_forward(self.env.model, self.env.data)
        self.obs = self.env._obs()
        self.active_target = True
        self.arrived = False
        self.arrival_count = 0
        self.pillar_blocked_warned = False
        self.get_logger().info(
            f"[NUEVO TARGET {label}] XYZ=({xyz[0]:+.3f}, {xyz[1]:+.3f}, {xyz[2]:+.3f}) m"
        )

    def _on_target_xyz(self, msg: Point):
        self._set_goal_xyz(np.array([msg.x, msg.y, msg.z], dtype=float), "XYZ")

    def _on_target_joints(self, msg: Point):
        """Recibe (S_deg, E_deg, Z_mm) en coordenadas reales de SR-Code-V6.5, valida pilar y convierte a XYZ de MuJoCo."""
        s_hw = float(np.clip(msg.x, -90.0, 90.0))
        e_hw = float(np.clip(msg.y, -180.0, 180.0))
        z_hw = float(np.clip(msg.z, 0.0, 177.0))
        if not is_safe_pose(s_hw, e_hw):
            self.get_logger().error(
                f"TARGET RECHAZADO POR COLISION CON PILAR: S={s_hw:.1f} deg, E={e_hw:.1f} deg"
            )
            return
        s_sim = -s_hw if self.invert_s else s_hw
        e_sim = -e_hw if self.invert_e else e_hw
        z_sim = (177.0 - z_hw) if self.invert_z else z_hw
        q_rad_m = np.array([s_sim, e_sim, z_sim / 1000.0], dtype=float) * self.env.scale
        xyz = self.env.tcp_at_q(q_rad_m)
        self._set_goal_xyz(xyz, f"JOINTS_HW S={s_hw:.1f} E={e_hw:.1f} Z={z_hw:.1f}mm")

    def _on_gripper(self, msg: Point):
        """msg.x = muneca W (0..180 deg), msg.y = garra C (0..100%)."""
        w_deg = float(np.clip(msg.x, 0.0, 180.0))
        c_pct = float(np.clip(msg.y, 0.0, 100.0))
        cmd = f"W{w_deg:.1f} C{c_pct:.1f}"
        self.get_logger().info(f"[GRIPPER] {cmd}")
        if self.hw is not None and not self.estop:
            self.hw.send_line(cmd)

    def _on_estop(self, msg: Bool):
        self.estop = bool(msg.data)
        if self.estop:
            self.active_target = False
            self.get_logger().error("!!! PARADA DE EMERGENCIA ACTIVADA -> enviando 'D' !!!")
            if self.hw is not None:
                self.hw.send_line("D")
        else:
            self.get_logger().warn("Parada de emergencia liberada. Re-activando motores ('A').")
            if self.hw is not None:
                self.hw.send_line("A")

    def _on_raw_cmd(self, msg: String):
        cmd = msg.data.strip()
        if not cmd:
            return
        self.get_logger().info(f"[CMD DIRECTO] {cmd}")
        if cmd.upper() == "G":
            # Sincronizar gemelo digital a la postura post-Homing del firmware (S=0, E=0, Z=100mm)
            home_xyz = self.env.tcp_at_q(self.home_q)
            self.obs, _ = self.env.reset(
                seed=100000, options={"start_q": self.home_q, "goal_xyz": home_xyz}
            )
            self.active_target = False
            self.arrived = False
            self.arrival_count = 0
            self.last_tx_cmd = (0.0, 0.0, 100.0)
        if self.hw is not None:
            self.hw.send_line(cmd)

    def _command_to_hw_units(self):
        q = self.env.command
        s_deg = float(np.degrees(q[0])) * (-1.0 if self.invert_s else 1.0)
        e_deg = float(np.degrees(q[1])) * (-1.0 if self.invert_e else 1.0)
        z_mm = float(q[2] * 1000.0)
        if self.invert_z:
            z_mm = 177.0 - z_mm
        s_deg = float(np.clip(s_deg, -90.0, 90.0))
        e_deg = float(np.clip(e_deg, -180.0, 180.0))
        z_mm = float(np.clip(z_mm, 0.0, 177.0))
        return s_deg, e_deg, z_mm

    def _control_step(self):
        just_arrived = False
        if self.active_target and not self.estop:
            action, _ = self.policy.predict(self.obs, deterministic=True)
            self.obs, _, _, _, info = self.env.step(action)
            self.env.done = False  # Control continuo entre metas
            if self.arrival_latch:
                dist_mm = info["distance_m"] * 1000.0
                speed_mm_s = info["tcp_speed_m_s"] * 1000.0
                if dist_mm <= self.arrival_tol_mm and speed_mm_s <= self.arrival_speed_mm_s:
                    self.arrival_count += 1
                    if self.arrival_count >= self.arrival_hold_steps:
                        just_arrived = True
                        self.arrived = True
                        self.active_target = False
                        self.env.command_velocity = np.zeros(3)
                        self.env.previous_action = np.zeros(3)
                        self.get_logger().info(
                            f"[LLEGADA] Meta alcanzada (dist={dist_mm:.2f} mm, vel={speed_mm_s:.1f} mm/s). "
                            "Consigna congelada hasta nuevo objetivo."
                        )
                else:
                    self.arrival_count = 0

        s_deg, e_deg, z_mm = self._command_to_hw_units()
        safe = is_safe_pose(s_deg, e_deg)

        if not safe:
            if not self.pillar_blocked_warned:
                self.get_logger().error(
                    f"[ESCUDO PILAR] Comando bloqueado por posible colision: S={s_deg:.1f}, E={e_deg:.1f}"
                )
                self.pillar_blocked_warned = True
        else:
            self.pillar_blocked_warned = False
            now = time.monotonic()
            if self.hw is not None and (self.active_target or just_arrived) and not self.estop:
                changed = self.last_tx_cmd is None or (
                    abs(s_deg - self.last_tx_cmd[0]) >= 0.25
                    or abs(e_deg - self.last_tx_cmd[1]) >= 0.25
                    or abs(z_mm - self.last_tx_cmd[2]) >= 0.20
                )
                if just_arrived or (changed and (now - self.last_tx_time) >= self.serial_period):
                    self.hw.send_line(f"S{s_deg:.2f} E{e_deg:.2f} Z{z_mm:.2f}")
                    self.last_tx_cmd = (s_deg, e_deg, z_mm)
                    self.last_tx_time = now

        # Publicar JointState para RViz
        q_sim = self.env.data.qpos[self.env.qids]
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ["joint_1", "joint_2", "joint_z"]
        js.position = [float(q_sim[0]), float(q_sim[1]), float(q_sim[2])]
        self.joint_pub.publish(js)

        # Publicar Marker de objetivo para RViz
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.header.stamp = js.header.stamp
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(self.env.goal[0])
        marker.pose.position.y = float(self.env.goal[1])
        marker.pose.position.z = float(self.env.goal[2])
        marker.scale.x = marker.scale.y = marker.scale.z = 0.020
        marker.color.a = 0.85
        marker.color.r = 0.0 if safe else 1.0
        marker.color.g = 1.0 if safe else 0.0
        marker.color.b = 1.0 if safe else 0.0
        self.marker_pub.publish(marker)

    def _publish_status(self):
        tcp = self.env.data.site_xpos[self.env.site]
        dist_mm = float(np.linalg.norm(self.env.goal - tcp) * 1000.0)
        s_deg, e_deg, z_mm = self._command_to_hw_units()
        payload = {
            "active_target": self.active_target,
            "arrived": self.arrived,
            "estop": self.estop,
            "enable_hardware": self.enable_hardware,
            "hw_connected": bool(self.hw and self.hw.connected),
            "pillar_safe": is_safe_pose(s_deg, e_deg),
            "distance_mm": round(dist_mm, 2),
            "cmd_deg_mm": {"S": round(s_deg, 2), "E": round(e_deg, 2), "Z": round(z_mm, 2)},
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def destroy_node(self):
        if self.hw is not None:
            self.hw.close()
        self.env.close()
        super().destroy_node()


def main(args=None):
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = ScaraSACHardwareBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
