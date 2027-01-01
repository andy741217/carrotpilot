"""Synthetic offline inputs. Optional local archive is never required."""
from pathlib import Path
import numpy as np


def profiles():
    archive = Path(__file__).with_name("profiles.npz")
    if archive.exists():
        with np.load(archive, allow_pickle=False) as data:
            return dict(data)
    result = {}
    for suffix, speed, duration in [("", 4.5, 7), ("2", 5., 6), ("3", 3.5, 6)]:
        t = np.arange(0, duration + 4, 0.01)
        x = np.clip((t - 2) / duration, 0, 1)
        curve = np.sin(np.pi * x)**2 * np.pi / (duration * speed)
        for name, sign in (("left", -1), ("right", 1)):
            result[name + suffix] = np.stack([np.full_like(t, speed), sign * curve])
    return result
