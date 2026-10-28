"""가짜 센서 표면: 평면 아래 깊이 × 강성 = 누르는 힘, 접선 속도 반대 방향으로 마찰력 = μ × 누르는 힘.

sim/mock_rft.MockRFTSerial(arm=, surface=)에 넣는다. 접선 이동 중 횡력이 생기는지(f_lat 한계) 시험하려는 것.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np


@dataclass
class FlatSurface:
    point: Tuple[float, float, float] = (0.40, 0.0, 0.0)    # 표면 위 한 점 [m, 베이스]
    normal: Tuple[float, float, float] = (0.0, 0.0, 1.0)    # 위쪽 법선
    k_N_per_mm: float = 8.0
    mu: float = 0.3                                          # 마찰계수

    def __post_init__(self):
        n = np.asarray(self.normal, float)
        self.n = n / np.linalg.norm(n)
        self.p = np.asarray(self.point, float)

    def depth_m(self, xyz: Sequence[float]) -> float:
        return max(0.0, float((self.p - np.asarray(xyz[:3], float)) @ self.n))

    def force_N(self, xyz: Sequence[float]) -> float:
        return self.k_N_per_mm * self.depth_m(xyz) * 1e3

    def lateral_N(self, xyz: Sequence[float], vel: Sequence[float]) -> List[float]:
        """접선 속도 반대 방향 마찰력 [Fx, Fy] (베이스 좌표, 센서가 받는 힘)."""
        fz = self.force_N(xyz)
        if fz <= 0:
            return [0.0, 0.0]
        v = np.asarray(vel[:3], float)
        v = v - (v @ self.n) * self.n
        s = np.linalg.norm(v)
        if s < 1e-6:
            return [0.0, 0.0]
        f = -self.mu * fz * v / s
        return [float(f[0]), float(f[1])]
