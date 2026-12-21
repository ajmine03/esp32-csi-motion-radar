#!/usr/bin/env python3
"""
ESP32 CSI Motion Radar - 2D live heatmap and motion score viewer.

Usage:
    python3 laptop/wifi_radar_2d.py <ESP32_IP>
"""

import sys
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from csi_radar_core import (
    CSIClient,
    DEFAULT_CALIB_S,
    DEFAULT_HOLD_S,
    DEFAULT_SENSITIVITY,
    DEFAULT_WINDOW,
    compute_metrics,
    compute_threshold,
)


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit("Usage: python3 laptop/wifi_radar_2d.py <ESP32_IP>")

    esp_ip = sys.argv[1]
    client = CSIClient(esp_ip)
    client.start()

    plt.style.use("dark_background")
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7), gridspec_kw={"height_ratios": [2, 1]})
    fig.canvas.manager.set_window_title("ESP32 CSI Motion Radar (2D)")
    title = fig.suptitle("Starting...", fontsize=22, fontweight="bold")

    scores: deque[float] = deque(maxlen=300)
    (line,) = ax2.plot([], [], lw=2, color="#00e5ff")
    thr_line = ax2.axhline(0, ls="--", color="red", alpha=0.7)
    ax2.set_xlim(0, scores.maxlen)
    ax2.set_ylabel("motion score")

    state = {
        "calib_start": None,
        "calib": [],
        "thr": None,
        "last_motion": 0.0,
        "rate_t": time.time(),
        "rate_n": 0,
        "fps": 0.0,
    }

    def update(_frame):
        snap, total = client.snapshot()
        now = time.time()
        if now - state["rate_t"] >= 1.0:
            state["fps"] = (total - state["rate_n"]) / (now - state["rate_t"])
            state["rate_t"], state["rate_n"] = now, total

        metrics = compute_metrics(snap, DEFAULT_WINDOW)
        if metrics is None:
            title.set_text(f"Waiting for CSI... ({len(snap)} frames)")
            title.set_color("white")
            return

        scores.append(metrics.score)

        ax1.clear()
        ax1.imshow(metrics.matrix.T, aspect="auto", origin="lower", cmap="magma", interpolation="nearest")
        ax1.set_ylabel("WiFi subcarrier")
        ax1.set_xticks([])
        ax1.set_title(
            f"CSI live  |  {state['fps']:.0f} frames/s  |  RSSI {metrics.rssi} dBm",
            fontsize=10,
        )

        line.set_data(range(len(scores)), list(scores))
        top = max(max(scores) * 1.2, (state["thr"] or 0.0) * 1.5, 1.0)
        ax2.set_ylim(0, top)

        if state["thr"] is None:
            if state["calib_start"] is None:
                state["calib_start"] = now
            elapsed = now - state["calib_start"]
            state["calib"].append(metrics.score)
            if elapsed < DEFAULT_CALIB_S:
                title.set_text(f"Calibrating - keep room still ({DEFAULT_CALIB_S - elapsed:.0f}s)")
                title.set_color("#aaaaaa")
                return
            med, mad, thr = compute_threshold(state["calib"], DEFAULT_SENSITIVITY)
            state["thr"] = thr
            thr_line.set_ydata([thr, thr])
            print(f"Calibrated: baseline {med:.2f} (spread {mad:.2f}), threshold {thr:.2f}")

        if metrics.score > state["thr"]:
            state["last_motion"] = now
        if now - state["last_motion"] < DEFAULT_HOLD_S:
            title.set_text("MOTION DETECTED")
            title.set_color("#ff3b3b")
        else:
            title.set_text("Room still")
            title.set_color("#3bff7a")

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        client.stop()


if __name__ == "__main__":
    main()
