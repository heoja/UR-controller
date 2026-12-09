"""2×3 자리 그림. 센싱 영역(긴 변 × 짧은 변)을 직사각형으로 그리고 자리 6개를 번호와 함께 보인다.

클릭하면 자리를 켜고 끈다. 진행 중인 자리·끝난 자리·현재 압자 위치를 표시한다.
좌표: u = 긴 변, v = 짧은 변, 원점 = 왼쪽 아래 모서리. P1 · P2 · P3는 자리 1 · nu · nu+1 중심 (압자를 놓고 기록하는 곳).
"""

from __future__ import annotations

from typing import Iterable, List, Optional, Sequence

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QWidget

from gui.theme import C, MONO


def site_centers(long_mm: float, short_mm: float, nu: int = 3, nv: int = 2) -> List[tuple]:
    """자리 중심 (u_mm, v_mm). 번호는 1부터, v가 낮은 줄(P1 쪽)부터 u 방향으로 센다."""
    du, dv = long_mm / nu, short_mm / nv
    return [((i + 0.5) * du, (j + 0.5) * dv) for j in range(nv) for i in range(nu)]


class SiteView(QWidget):
    changed = Signal()                      # 켜고 끈 자리가 바뀜

    def __init__(self, long_mm: float = 25.0, short_mm: float = 18.0, nu: int = 3, nv: int = 2, parent=None):
        super().__init__(parent)
        self.long_mm, self.short_mm, self.nu, self.nv = long_mm, short_mm, nu, nv
        self.enabled = [True] * (nu * nv)
        self.current: Optional[int] = None  # 진행 중 자리 (0부터)
        self.done: set = set()
        self.marker: Optional[tuple] = None  # 압자 위치 (u_mm, v_mm)
        self.setMinimumHeight(150)
        self.setCursor(Qt.PointingHandCursor)

    def set_size(self, long_mm: float, short_mm: float):
        self.long_mm, self.short_mm = long_mm, short_mm
        self.update()

    def set_progress(self, current: Optional[int], done: Iterable[int]):
        self.current, self.done = current, set(done)
        self.update()

    def set_marker(self, uv: Optional[Sequence[float]]):
        self.marker = tuple(uv) if uv is not None else None
        self.update()

    def selected(self) -> List[int]:
        return [i for i, on in enumerate(self.enabled) if on]

    # ── 그리기 ──
    def _rect(self) -> QRectF:
        m = 18
        w, h = self.width() - 2 * m, self.height() - 2 * m
        s = min(w / self.long_mm, h / self.short_mm)
        rw, rh = s * self.long_mm, s * self.short_mm
        return QRectF((self.width() - rw) / 2, (self.height() - rh) / 2, rw, rh)

    def _to_px(self, u: float, v: float) -> QPointF:
        r = self._rect()
        return QPointF(r.left() + u / self.long_mm * r.width(), r.bottom() - v / self.short_mm * r.height())

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = self._rect()
        p.setPen(QPen(QColor(C["border_strong"]), 1.5))
        p.setBrush(QColor(C["subtle"]))
        p.drawRect(r)
        du, dv = r.width() / self.nu, r.height() / self.nv
        f = QFont(MONO.split(",")[0])
        f.setPointSizeF(10)
        f.setBold(True)
        p.setFont(f)
        for k, (u, v) in enumerate(site_centers(self.long_mm, self.short_mm, self.nu, self.nv)):
            c = self._to_px(u, v)
            cell = QRectF(c.x() - du / 2, c.y() - dv / 2, du, dv)
            if k == self.current:
                fill, edge, txt = C["accent_tint"], C["accent"], C["accent_press"]
            elif not self.enabled[k]:
                fill, edge, txt = C["bg"], C["border"], C["faint"]
            elif k in self.done:
                fill, edge, txt = C["ok_tint"], C["ok"], C["ok"]
            else:
                fill, edge, txt = C["card"], C["border_strong"], C["text2"]
            p.setPen(QPen(QColor(edge), 1))
            p.setBrush(QColor(fill))
            p.drawRect(cell.adjusted(2, 2, -2, -2))
            p.setPen(QColor(txt))
            p.drawText(cell, Qt.AlignCenter, str(k + 1))
        # 티칭 점 P1·P2·P3 = 자리 1 · nu · nu+1 중심 (번호 아래에)
        p.setPen(QColor(C["muted"]))
        f.setPointSizeF(8)
        f.setBold(False)
        p.setFont(f)
        centers = site_centers(self.long_mm, self.short_mm, self.nu, self.nv)
        for name, k in (("P1", 0), ("P2", self.nu - 1), ("P3", self.nu)):
            c = self._to_px(*centers[k])
            p.drawText(QRectF(c.x() - du / 2, c.y() + 6, du, dv / 2 - 6), Qt.AlignHCenter | Qt.AlignTop, name)
        if self.marker:
            c = self._to_px(*self.marker)
            p.setPen(QPen(QColor(C["danger"]), 2))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(c, 5, 5)

    def mousePressEvent(self, ev):
        r = self._rect()
        if not r.contains(ev.position()):
            return
        i = int((ev.position().x() - r.left()) / r.width() * self.nu)
        j = int((r.bottom() - ev.position().y()) / r.height() * self.nv)
        k = min(j, self.nv - 1) * self.nu + min(i, self.nu - 1)
        self.enabled[k] = not self.enabled[k]
        self.update()
        self.changed.emit()
