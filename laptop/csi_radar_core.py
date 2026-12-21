"""Shared CSI UDP transport, subcarrier normalization, and motion scoring."""

from __future__ import annotations

import socket
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Optional

import numpy as np

PING_PORT = 5000
CSI_PORT = 5001
DEFAULT_RATE_HZ = 100
DEFAULT_WINDOW = 100       # frames per motion score (~1 s at 100 Hz)
DEFAULT_HISTORY = 500      # frames retained for heatmap (~5 s)
DEFAULT_CALIB_S = 10.0     # still-room calibration duration
DEFAULT_HOLD_S = 1.5       # motion state hold time
DEFAULT_SENSITIVITY = 4.0  # lower = more sensitive


@dataclass
class MotionMetrics:
    score: float
    rssi: int
    dev: list[float]
    matrix: np.ndarray


def compute_metrics(frames: list[tuple[float, int, np.ndarray]], window: int) -> Optional[MotionMetrics]:
    """Compute normalized motion score and per-subcarrier disturbance."""
    if len(frames) < window:
        return None

    target_len = len(frames[-1][2])
    filtered = [f for f in frames if len(f[2]) == target_len]
    if len(filtered) < window:
        return None

    full_matrix = np.stack([f[2] for f in filtered])
    win_matrix = full_matrix[-window:]

    keep = win_matrix.mean(axis=0) > 2.0  # drop null/guard subcarriers
    if int(keep.sum()) < 10:
        return None

    norm = win_matrix[:, keep]
    norm = norm / norm.mean(axis=1, keepdims=True)  # cancel router auto-gain jumps
    sd = norm.std(axis=0)
    score = float(sd.mean() * 100.0)

    # Per-subcarrier disturbance normalized to [0, 1] for visualization
    dev = np.clip(np.abs(norm[-1] - norm.mean(axis=0)) / (sd + 1e-3) / 3.0, 0.0, 1.0)
    return MotionMetrics(
        score=score,
        rssi=int(filtered[-1][1]),
        dev=[round(float(v), 2) for v in dev],
        matrix=full_matrix,
    )


def compute_threshold(samples: list[float], sensitivity: float = DEFAULT_SENSITIVITY) -> tuple[float, float, float]:
    """Compute robust (median, mad, threshold) from calibration scores."""
    tail = np.array(samples[len(samples) // 3:], dtype=np.float64)
    med = float(np.median(tail))
    mad = float(np.median(np.abs(tail - med)) * 1.4826)
    thr = med + max(sensitivity * mad, 0.35 * med)
    thr = float(min(thr, 1.8 * med))
    return med, mad, thr


class CSIClient:
    """Background UDP ping sender and CSI frame receiver."""

    def __init__(
        self,
        esp_ip: str,
        ping_port: int = PING_PORT,
        csi_port: int = CSI_PORT,
        rate_hz: int = DEFAULT_RATE_HZ,
        history: int = DEFAULT_HISTORY,
    ) -> None:
        self.esp_ip = esp_ip
        self.ping_port = ping_port
        self.csi_port = csi_port
        self.rate_hz = rate_hz

        self.frames: deque[tuple[float, int, np.ndarray]] = deque(maxlen=history)
        self._lock = threading.Lock()
        self._rx_total = 0
        self._running = False
        self._threads: list[threading.Thread] = []

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._threads = [
            threading.Thread(target=self._sender_loop, daemon=True),
            threading.Thread(target=self._receiver_loop, daemon=True),
        ]
        for t in self._threads:
            t.start()

    def stop(self) -> None:
        self._running = False

    def snapshot(self) -> tuple[list[tuple[float, int, np.ndarray]], int]:
        with self._lock:
            return list(self.frames), self._rx_total

    def _sender_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        gap = 1.0 / self.rate_hz
        nxt = time.perf_counter()
        while self._running:
            try:
                sock.sendto(b"p", (self.esp_ip, self.ping_port))
            except OSError:
                pass
            nxt += gap
            delay = nxt - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.perf_counter()
        sock.close()

    def _receiver_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.csi_port))
        sock.settimeout(0.5)
        while self._running:
            try:
                data, _ = sock.recvfrom(512)
            except socket.timeout:
                continue
            if len(data) < 2:
                continue
            rssi, n = struct.unpack_from("bB", data, 0)
            if n == 0 or len(data) < 2 + n:
                continue
            amp = np.frombuffer(data, dtype=np.uint8, count=n, offset=2).astype(np.float32)
            with self._lock:
                self.frames.append((time.time(), rssi, amp))
                self._rx_total += 1
        sock.close()
