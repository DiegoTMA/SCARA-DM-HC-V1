"""
Inferencia ligera 100 % NumPy (sin JAX ni PyTorch) para las políticas SAC V1 entrenadas en MJX GPU.
Soporta tanto políticas estándar (frame_stack=1, 22 dims) como políticas RMA adaptativas
con historial (frame_stack=4, 88 dims) de forma transparente para ROS 2 Humble / Windows.
"""
import numpy as np


class PoliticaSacMjxNumpy:
    def __init__(self, npz_path: str):
        data = np.load(npz_path, allow_pickle=False)
        self.use_norm = bool(data["use_norm"]) if "use_norm" in data else False
        self.frame_stack = int(data["frame_stack"]) if "frame_stack" in data else 1
        if self.use_norm:
            self.obs_mean = data["obs_mean"].astype(np.float32)
            self.obs_std = np.maximum(data["obs_std"].astype(np.float32), 1e-6)
        self.weights = []
        self.biases = []
        i = 0
        while f"W_{i}" in data:
            self.weights.append(data[f"W_{i}"].astype(np.float32))
            self.biases.append(data[f"b_{i}"].astype(np.float32))
            i += 1
        assert len(self.weights) >= 2, "No se encontraron capas del actor en el archivo .npz"
        self._hist = None

    def reset_history(self):
        self._hist = None

    def predict(self, obs: np.ndarray, deterministic: bool = True):
        raw = np.asarray(obs, dtype=np.float32)
        if self.frame_stack > 1 and raw.shape[-1] == 22:
            if self._hist is None:
                self._hist = np.repeat(raw[None, :], self.frame_stack, axis=0)
            else:
                self._hist = np.concatenate([self._hist[1:], raw[None, :]], axis=0)
            x = self._hist.reshape(-1)
        else:
            x = raw
        if self.use_norm:
            x = np.clip((x - self.obs_mean) / self.obs_std, -10.0, 10.0)
        for W, b in zip(self.weights[:-1], self.biases[:-1]):
            x = np.maximum(0.0, x @ W + b)
        out = x @ self.weights[-1] + self.biases[-1]
        act_dim = out.shape[-1] // 2
        mean = out[..., :act_dim]
        return np.tanh(mean).astype(np.float32), None
