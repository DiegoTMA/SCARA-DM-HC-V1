import numpy as np

class ScaraKinematics:
    def __init__(self):
        # Longitudes reales de eje a eje en metros
        self.l1 = 0.18  # 18 cm
        self.l2 = 0.19  # 19 cm

    def forward_kinematics(self, q1, q2, qz):
        """
        Calcula la posicion cartesiana [x, y, z] del efector final.
        q1: angulo base en radianes
        q2: angulo codo en radianes
        qz: desplazamiento lineal util del eje Z en metros
        """
        x = self.l1 * np.cos(q1) + self.l2 * np.cos(q1 + q2)
        y = self.l1 * np.sin(q1) + self.l2 * np.sin(q1 + q2)
        z = qz
        return np.array([x, y, z], dtype=np.float32)
