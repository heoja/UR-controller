"""가짜 센서 표면: 평면 아래 깊이 × 강성 = 누르는 힘. 횡력은 붙었다 미끄러지는 탄성 마찰:
닿은 곳(고정점)에서 평면과 나란히 벗어난 거리 × 접선 강성 k_t, 단 μ × 누르는 힘을 넘으면 미끄러진다
(고정점이 따라와 횡력 = μ × 누르는 힘). 떼면 고정점이 사라진다.

sim/mock_rft.MockRFTSerial(arm=, surface=)에 넣는다. 전단이 횡력 목표(f_shear)에서 멈추는지, f_lat 한계를 시험하려는 것.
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
    kt_N_per_mm: float = 2.0                                 # 접선 강성 (미끄러지기 전)

    def __post_init__(self):
        n = np.asarray(self.normal, float)
        self.n = n / np.linalg.norm(n)
        self.p = np.asarray(self.point, float)
        self.anchor = None                                   # 붙어 있는 고정점 (평면에 내린 점)

    def depth_m(self, xyz: Sequence[float]) -> float:
        return max(0.0, float((self.p - np.asarray(xyz[:3], float)) @ self.n))

    def force_N(self, xyz: Sequence[float]) -> float:
        return self.k_N_per_mm * self.depth_m(xyz) * 1e3

    def lateral_N(self, xyz: Sequence[float], vel: Sequence[float] = (0.0, 0.0, 0.0)) -> List[float]:
        """탄성 마찰 [Fx, Fy] (베이스 좌표, 센서가 받는 힘). vel은 쓰지 않는다 (예전 호출과 맞추려고 남김)."""
        fz = self.force_N(xyz)
        x = np.asarray(xyz[:3], float)
        x = x - ((x - self.p) @ self.n) * self.n             # 평면에 내린 점
        if fz <= 0:
            self.anchor = None
            return [0.0, 0.0]
        if self.anchor is None:
            self.anchor = x
        f = -self.kt_N_per_mm * 1e3 * (x - self.anchor)
        mag, lim = float(np.linalg.norm(f)), self.mu * fz
        if mag > lim:                                        # 미끄러짐: 고정점이 끌려와 횡력 = μ × 누르는 힘
            f *= lim / mag
            self.anchor = x + f / (self.kt_N_per_mm * 1e3)
        return [float(f[0]), float(f[1])]
