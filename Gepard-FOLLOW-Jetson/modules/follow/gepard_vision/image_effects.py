"""Reproducible image degradation for the SIM_VISION camera only.

The input is an RGB frame and its exposure timestamp; no vehicle state enters
this model. A small optical blur and contrast veil precede additive luminance
noise (shared by RGB channels). This is not a calibrated sensor/weather model.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class ImageEffects:
    enabled: bool = False
    noise_stddev: float = 3.0
    blur_sigma_px: float = 0.35
    haze_strength: float = 0.0
    seed: int = 17

    def __post_init__(self):
        if not isinstance(self.enabled, bool):
            raise ValueError('Image-effects enabled must be a boolean')
        for name in ('noise_stddev', 'blur_sigma_px', 'haze_strength'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        if self.haze_strength > 1:
            raise ValueError('haze_strength must be in [0, 1]')
        if not isinstance(self.seed, int) or self.seed < 0:
            raise ValueError('Image-effects seed must be a nonnegative integer')

    @property
    def label(self):
        if not self.enabled:
            return 'image effects OFF'
        return f'szum {self.noise_stddev:g} | rozmycie {self.blur_sigma_px:g}px | mgla {self.haze_strength:.0%}'

    def apply(self, rgb, frame_time_ns):
        """Return an independent uint8 frame; never mutate the camera input.

        Seeding each exposure separately means skipped frames or a slower
        renderer cannot change the perturbation applied to another exposure.
        """
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ValueError('Expected uint8 RGB image')
        if not isinstance(frame_time_ns, int) or frame_time_ns < 0:
            raise ValueError('Frame exposure timestamp must be a nonnegative integer')
        if not self.enabled:
            return rgb.copy()
        degraded = (cv2.GaussianBlur(rgb, (0, 0), self.blur_sigma_px)
                    if self.blur_sigma_px > 0 else rgb.copy())
        if self.haze_strength > 0:
            # Controlled contrast veil, not a depth-dependent weather model.
            degraded = cv2.addWeighted(degraded, 1-self.haze_strength,
                                      np.full_like(degraded, 210), self.haze_strength, 0)
        if self.noise_stddev > 0:
            # OpenCV's thread-local RNG avoids large float temporaries and is
            # much faster here than generating full RGB arrays in Python/NumPy.
            cv2.setRNGSeed((self.seed ^ frame_time_ns ^ (frame_time_ns >> 32)) & 0x7fffffff)
            noise = np.empty(rgb.shape[:2], dtype=np.int16)
            cv2.randn(noise, 0, self.noise_stddev)
            degraded = cv2.add(degraded, cv2.merge((noise, noise, noise)), dtype=cv2.CV_8U)
        return degraded
