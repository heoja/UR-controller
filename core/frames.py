"""센서 평면 좌표계 (계획2 §1).

센싱 영역의 1/nu × 1/nv(2×3이면 1/6)를 덮는 압자를 자리 1 · nu · nu+1 (2×3이면 1 · 3 · 4번) 위에 가운데 맞춰
살짝 닿게 놓고 P1 · P2 · P3로 기록한다. 압자 면 전체로 닿으므로 모서리 한 점에 맞추는 것보다 덜 흔들린다.
  P1 = 자리 1 중심 (P1 모서리 칸), P2 = 자리 nu 중심 (긴 변 끝 칸), P3 = 자리 nu+1 중심 (짧은 변 쪽 다음 줄 첫 칸)
  u = P1→P2 (긴 변), n = u × (P3−P1) 을 위(베이스 +Z)로, v = n × u (짧은 변, u에 수직)
  칸 간격 du = |P1P2| / (nu−1), dv = (P3−P1)·v (바로 옆 줄)  → 긴 변 = nu·du, 짧은 변 = nv·|dv|
  원점 = P1 − du/2·u − dv/2·v (자리 1 칸의 바깥 모서리, 예전 P1 모서리와 같은 자리)
  T = [u v n | 원점]  (4×4, 열이 축, 마지막 열이 원점)
깊이 0 = 이 평면. 누르는 방향 = −n. 접선 이동 = u·v. 측정 중 툴 자세는 툴 Z = −n (압자 면 ∥ 평면, normal_rotvec).
자리 중심은 원점에서 잰 변 길이를 nu × nv로 나눈 칸의 중심이다. 자리 1 · nu 중심은 기록한 P1 · P2와 같고,
자리 nu+1 중심은 P3를 v 방향으로만 본 점이다 (P3가 u로 어긋난 만큼은 skew로 보인다).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence

import numpy as np
from scipy.spatial.transform import Rotation


def _arr(p) -> np.ndarray:
    return np.asarray(p, dtype=float)


def _axes(p1, p2, p3):
    p1, p2, p3 = _arr(p1)[:3], _arr(p2)[:3], _arr(p3)[:3]
    u = p2 - p1
    u /= np.linalg.norm(u)
    n = np.cross(u, p3 - p1)
    n /= np.linalg.norm(n)
    if n[2] < 0:
        n = -n
    return u, np.cross(n, u), n


def _check_grid(nu: int, nv: int):
    if nu < 2 or nv < 2:
        raise ValueError(f"site-center teaching needs at least 2 sites along each side (nu={nu}, nv={nv})")


def plane_frame(p1, p2, p3, nu: int = 3, nv: int = 2) -> np.ndarray:
    """P1 · P2 · P3 = 자리 1 · nu · nu+1 중심. 원점은 자리 1 칸의 바깥 모서리로 옮긴다."""
    _check_grid(nu, nv)
    u, v, n = _axes(p1, p2, p3)
    p1 = _arr(p1)[:3]
    du = float((_arr(p2)[:3] - p1) @ u) / (nu - 1)
    dv = float((_arr(p3)[:3] - p1) @ v)                 # 부호 있음: P3가 v의 −쪽이면 원점도 그쪽 반대로
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = u, v, n, p1 - 0.5 * du * u - 0.5 * dv * v
    return T


@dataclass
class PlaneCheck:
    long_mm: float        # 긴 변 = |P1P2| · nu/(nu−1)
    short_mm: float       # 짧은 변 = P1P3를 v에 투영 · nv
    skew_mm: float        # P1P3의 u 성분 (P3가 P1 바로 옆 줄이면 0)
    angle_deg: float      # P1P2와 P1P3 사이 각 (직각이면 90)
    tilt_deg: float       # 법선과 베이스 +Z 사이 각
    v_sign: float         # P3가 v의 +쪽이면 +1 (plane_frame이 n을 위로 뒤집었을 때 −1)

    def to_dict(self) -> dict:
        return {k: round(float(v), 4) for k, v in self.__dict__.items()}


def check_plane(p1, p2, p3, nu: int = 3, nv: int = 2) -> PlaneCheck:
    _check_grid(nu, nv)
    u, v, n = _axes(p1, p2, p3)
    a, b = _arr(p2)[:3] - _arr(p1)[:3], _arr(p3)[:3] - _arr(p1)[:3]
    cos = float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)))
    return PlaneCheck(long_mm=float(np.linalg.norm(a)) * 1e3 * nu / (nu - 1),
                      short_mm=abs(float(b @ v)) * 1e3 * nv,
                      skew_mm=float(b @ u) * 1e3, angle_deg=math.degrees(math.acos(max(-1.0, min(1.0, cos)))),
                      tilt_deg=math.degrees(math.acos(max(-1.0, min(1.0, float(n[2]))))),
                      v_sign=1.0 if float(b @ v) >= 0 else -1.0)


def site_centers_uv(long_mm: float, short_mm: float, nu: int = 3, nv: int = 2) -> List[tuple]:
    """자리 중심 (u_mm, v_mm). 번호는 v가 낮은 줄(P1 쪽)부터 u 방향으로 (gui/site_view와 같은 순서)."""
    du, dv = long_mm / nu, short_mm / nv
    return [((i + 0.5) * du, (j + 0.5) * dv) for j in range(nv) for i in range(nu)]


def site_centers_base(T: np.ndarray, chk: PlaneCheck, nu: int = 3, nv: int = 2) -> List[np.ndarray]:
    """자리 중심을 베이스 좌표 [m]로. P3가 v의 −쪽에 있었으면 그쪽으로 간다."""
    out = []
    for u_mm, v_mm in site_centers_uv(chk.long_mm, chk.short_mm, nu, nv):
        out.append(T[:3, 3] + T[:3, 0] * u_mm * 1e-3 + T[:3, 1] * chk.v_sign * v_mm * 1e-3)
    return out


def base_to_uv(T: np.ndarray, xyz, v_sign: float = 1.0) -> tuple:
    """베이스 좌표 → (u_mm, v_mm, h_mm). h는 평면 위 높이 (+ = 위)."""
    d = (_arr(xyz)[:3] - T[:3, 3]) * 1e3
    return float(d @ T[:3, 0]), float(d @ T[:3, 1]) * v_sign, float(d @ T[:3, 2])


# ── 자세 ──
def closest_rotvec(r: Sequence[float], ref: Sequence[float]) -> np.ndarray:
    """같은 회전의 두 회전벡터 표현(θ·a, (θ−2π)·a) 중 ref에 가까운 쪽. 압자가 아래를 보면 각이 π 근처라 뒤집히기 쉽다."""
    r = _arr(r)
    ang = np.linalg.norm(r)
    if ang < 1e-9:
        return r
    alt = r * (1.0 - 2.0 * math.pi / ang)
    return alt if np.linalg.norm(alt - _arr(ref)) < np.linalg.norm(r - _arr(ref)) else r


def _tool_z_to(current: Sequence[float], z) -> np.ndarray:
    """툴 Z를 z 방향으로 세운 자세. 툴 X는 지금 툴 X를 z에 수직인 면에 투영한 방향 (요 각 유지, 기울기만 바뀜)."""
    R = Rotation.from_rotvec(_arr(current)).as_matrix()
    z = _arr(z) / np.linalg.norm(z)
    x = R[:, 0] - (R[:, 0] @ z) * z
    if np.linalg.norm(x) < 1e-6:                 # 툴 X가 거의 z와 나란하면 툴 Y로 정한다
        x = np.cross(R[:, 1], z)
    x /= np.linalg.norm(x)
    Rt = np.column_stack([x, np.cross(z, x), z])
    return closest_rotvec(Rotation.from_matrix(Rt).as_rotvec(), current)


def vertical_rotvec(current: Sequence[float]) -> np.ndarray:
    """툴 Z = 베이스 −Z (연직 아래). 티칭 전 첫 설치용."""
    return _tool_z_to(current, [0.0, 0.0, -1.0])


def normal_rotvec(current: Sequence[float], T: np.ndarray) -> np.ndarray:
    """툴 Z = −법선 (압자 면 ∥ 센서 평면). 측정 자세. 요는 current 그대로 (CapChar 2026-11판과 같음)."""
    return _tool_z_to(current, -_arr(T)[:3, 2])


def tilt_from_vertical_deg(rotvec: Sequence[float]) -> float:
    R = Rotation.from_rotvec(_arr(rotvec)).as_matrix()
    return float(np.degrees(np.arccos(np.clip(-R[2, 2], -1.0, 1.0))))


def tilt_from_normal_deg(rotvec: Sequence[float], T: np.ndarray) -> float:
    """툴 Z와 −법선 사이 각 (0 = 압자 면이 센서 평면과 평행)."""
    tz = Rotation.from_rotvec(_arr(rotvec)).as_matrix()[:, 2]
    return float(np.degrees(np.arccos(np.clip(-tz @ _arr(T)[:3, 2], -1.0, 1.0))))


def on_plane(T: np.ndarray, xyz) -> np.ndarray:
    """점을 평면에 법선 방향으로 내린 점 (그 자리 바로 아래 평면 위 점)."""
    p = _arr(xyz)[:3]
    return p - float((p - T[:3, 3]) @ T[:3, 2]) * T[:3, 2]


def tool_pose(T: np.ndarray, p, h: float, rotvec: Sequence[float]) -> List[float]:
    """평면 위 점 p에서 법선으로 h [m] (− = 평면 아래) 떨어진 UR 자세. 자세는 rotvec 그대로."""
    pos = _arr(p)[:3] + h * T[:3, 2]
    return [float(x) for x in (*pos, *rotvec)]
