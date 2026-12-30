"""Windows TCP <-> Serial bridge for SR-Code-V6.5 Arduino Mega + RAMPS 1.5.

Permite que ROS 2 en Ubuntu WSL2 hable con el puerto COM de Windows usando pyserial
sin necesidad de instalar usbipd. Incluye parada de emergencia automatica ('D') si
se cierra la conexion o se presiona Ctrl+C.
"""
import argparse
import socket
import threading
import time
import serial
from serial.tools import list_ports


class FakeArduino:
    """Simulador minimo de SR-Code-V6.5 para probar el puente sin conectar hardware."""
    def __init__(self):
        self.s, self.e, self.z, self.w, self.c = 0.0, 0.0, 100.0, 90.0, 0.0
        self.homed = False
        self.rx_lines = [b"Robot Firmware v9.0 (SIMULADO) - Booting...\n"]

    def write(self, data: bytes):
        line = data.decode("utf-8", errors="ignore").strip()
        if not line:
            return
        print(f"[SIM-TX -> Arduino] {line}", flush=True)
        for tok in line.split():
            u = tok.upper()
            if u == "G":
                self.homed = True
                self.s, self.e, self.z = 0.0, 0.0, 100.0
                self.rx_lines.append(b"Homing OK.\n")
            elif u == "D":
                self.rx_lines.append(b"Motores DESACTIVADOS (Posicion Guardada).\n")
            elif u == "A":
                self.rx_lines.append(b"Motores ACTIVADOS.\n")
            elif u == "P":
                msg = f"POS -> S:{self.s:.2f} E:{self.e:.2f} Z:{self.z:.2f} W:{self.w:.1f} C:{self.c:.1f}\n"
                self.rx_lines.append(msg.encode("utf-8"))
            elif u.startswith("X"):
                self.rx_lines.append(f"Motion Mode: {u}\n".encode("utf-8"))
            elif len(u) > 1 and u[0] in ("S", "E", "Z", "W", "C"):
                try:
                    val = float(u[1:])
                    setattr(self, u[0].lower(), val)
                except ValueError:
                    pass

    def readline(self) -> bytes:
        if self.rx_lines:
            return self.rx_lines.pop(0)
        time.sleep(0.02)
        return b""

    def close(self):
        pass


def list_available_ports():
    ports = list(list_ports.comports())
    if not ports:
        print("No se detectaron puertos COM conectados en Windows.")
    else:
        print("Puertos COM detectados:")
        for p in ports:
            print(f"  - {p.device}: {p.description}")
    return ports


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--puerto", help="Puerto COM del Arduino (ej. COM3). Si se omite, lista los puertos.")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--tcp-port", type=int, default=9999)
    p.add_argument("--simular", action="store_true", help="Simula respuestas del Arduino sin cable USB.")
    args = p.parse_args()

    if args.simular:
        ser = FakeArduino()
        print("Modo SIMULACION activo (sin hardware real).", flush=True)
    else:
        ports = list_available_ports()
        port_name = args.puerto
        if not port_name:
            arduino_ports = [pt.device for pt in ports if any(k in pt.description.lower() for k in ("arduino", "mega", "ch340", "cp210", "usb serial"))]
            if len(arduino_ports) == 1:
                port_name = arduino_ports[0]
                print(f"Auto-seleccionado: {port_name}", flush=True)
            else:
                print("\nEjecuta de nuevo indicando el puerto, por ejemplo:")
                print("  python puente_serial_windows.py --puerto COM3")
                return
        print(f"Abriendo {port_name} a {args.baud} baudios...", flush=True)
        ser = serial.Serial(port_name, args.baud, timeout=0.05)
        time.sleep(2.0)  # Esperar reinicio del Arduino Mega al abrir Serial

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", args.tcp_port))
    srv.listen(1)
    srv.settimeout(0.5)
    print(f"Puente TCP<->Serial escuchando en 0.0.0.0:{args.tcp_port}. Esperando a ROS 2 (WSL)...", flush=True)

    stop_event = threading.Event()
    client_lock = threading.Lock()
    active_client = {"conn": None}

    def serial_reader():
        while not stop_event.is_set():
            try:
                raw = ser.readline()
            except Exception as exc:
                print(f"[Serial ERROR] {exc}", flush=True)
                time.sleep(0.2)
                continue
            if raw:
                text = raw.decode("utf-8", errors="ignore").strip()
                if text:
                    print(f"[Arduino -> ROS] {text}", flush=True)
                with client_lock:
                    conn = active_client["conn"]
                    if conn is not None:
                        try:
                            conn.sendall(raw)
                        except OSError:
                            pass

    t_rx = threading.Thread(target=serial_reader, daemon=True)
    t_rx.start()

    try:
        while not stop_event.is_set():
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            print(f"[TCP] ROS 2 conectado desde {addr}", flush=True)
            with client_lock:
                active_client["conn"] = conn
            buf = b""
            try:
                while True:
                    chunk = conn.recv(1024)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        cmd = line.strip()
                        if cmd:
                            if not args.simular:
                                print(f"[ROS -> Arduino] {cmd.decode('utf-8', errors='ignore')}", flush=True)
                            ser.write(cmd + b"\n")
            except OSError:
                pass
            finally:
                with client_lock:
                    active_client["conn"] = None
                conn.close()
                print("[TCP] ROS 2 desconectado -> enviando parada segura 'D' al Arduino.", flush=True)
                try:
                    ser.write(b"D\n")
                except Exception:
                    pass
    except KeyboardInterrupt:
        print("\nCtrl+C recibido -> enviando parada segura 'D' al Arduino...", flush=True)
        try:
            ser.write(b"D\n")
            time.sleep(0.1)
        except Exception:
            pass
    finally:
        stop_event.set()
        srv.close()
        ser.close()


if __name__ == "__main__":
    main()
