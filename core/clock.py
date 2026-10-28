"""로봇 제어기 시각 → PC 시각 (CapChar core/sync.py의 ClockMap만).

robot.csv의 PC 시각은 "PC가 값을 읽은 때"라 실제 자세 시각보다 0–4 ms 늦다. 제어기 시각과 읽은 시각의 차이
d = t_pc − t_ctrl 중 최근 window_s 초의 최솟값을 시계 차이로 보면 지연이 가장 작았던 샘플에 맞춰진다.
t_sync = t_ctrl + min(d) − robot_latency_s. 이 값이 ft.csv의 t와 같은 시계다.
"""

from __future__ import annotations

import collections


class ClockMap:
    def __init__(self, window_s: float = 2.0, robot_latency_s: float = 0.0):
        self.window_s = window_s
        self.robot_latency_s = robot_latency_s
        self._d = collections.deque()               # (t_ctrl, d), d 단조 증가 (슬라이딩 최솟값)
        self.n = 0
        self.lag_sum = 0.0
        self.lag_max = 0.0

    def update(self, t_pc: float, t_ctrl: float) -> float:
        d = t_pc - t_ctrl
        q = self._d
        while q and q[-1][1] >= d:
            q.pop()
        q.append((t_ctrl, d))
        while q[0][0] < t_ctrl - self.window_s:
            q.popleft()
        t_sync = t_ctrl + q[0][1] - self.robot_latency_s
        lag = t_pc - t_sync
        self.n += 1
        self.lag_sum += lag
        self.lag_max = max(self.lag_max, lag)
        return t_sync

    def stats(self) -> dict:
        return {"robot_samples": self.n,
                "read_lag_mean_ms": round(self.lag_sum / self.n * 1e3, 3) if self.n else None,
                "read_lag_max_ms": round(self.lag_max * 1e3, 3)}
