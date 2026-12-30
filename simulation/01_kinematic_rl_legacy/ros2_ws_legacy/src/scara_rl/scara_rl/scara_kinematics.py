import numpy as np

class ScaraKinematics:
    def __init__(self, l1=0.18, l2=0.19, base_h=0.10):
        self.l1 = l1
        self.l2 = l2
        self.base_h = base_h

    def forward_kinematics(self, theta1, theta2, z):
        x = self.l1 * np.cos(theta1) + self.l2 * np.cos(theta1 + theta2)
        y = self.l1 * np.sin(theta1) + self.l2 * np.sin(theta1 + theta2)
        eff_z = z
        return np.array([x, y, eff_z], dtype=np.float32)
