"""시험 레시피 (YAML): 같은 힘 기준 시험을 언제든 똑같이 다시 돌리기 위한 파일 하나.

레시피는 힘으로 정한 시험만 담는다: 목표 Fz 계단, 전단 목표 횡력(f_shear), 속도, 유지 시간, 방향, 자리 번호, 반복 횟수,
안전 한계(f_stop · f_lat · t_max). 사람이 조그로 정한 좌표(평면 P1–P3)는 넣지 않는다. 평면은 장비 셋업 때 한 번 티칭하는
셋업 값이고, 같은 레시피를 어느 셋업에서 돌려도 같은 힘 조건의 시험이 된다.

단위는 GUI와 같다: 힘 N, 길이 mm, 속도 mm/s, 가속도 mm/s², 시간 s. 자리 번호는 1부터.
실행할 때마다 기록 폴더에 recipe.yaml로 남는다 (core/experiment.py). 그 파일을 GUI에서 Load하면 그 실행을 그대로 반복한다.
"""

from __future__ import annotations

from dataclasses import asdict, fields

import yaml

from core.experiment import DIRS, Params

VERSION = 1
MM = ("depth_max", "tan_max", "v_press", "v_tan", "a_tan", "lift")    # 레시피 mm ↔ Params m
PARAM_KEYS = tuple(f.name for f in fields(Params))
LIMIT_KEYS = ("f_stop", "f_lat", "t_max")
HEADER = ("# ShearRig recipe (force-based). Units: N, mm, mm/s, mm/s², s. Sites are numbered 1–6.\n"
          "# Press to each target Fz, then shear until |F lateral| reaches f_shear (tan_max is only a distance cap).\n"
          "# The sensor plane (P1–P3) is a setup value and is not part of the recipe.\n")


def make(params: dict, limits: dict, note: str = "") -> dict:
    """Params(SI, asdict 또는 GUI의 params()) · 안전 한계 → 레시피 dict (레시피 단위)."""
    p = {}
    for k in PARAM_KEYS:
        v = params[k]
        if k in MM:
            v = round(v * 1e3, 6)
        elif k == "sites":
            v = [int(s) + 1 for s in v]
        elif k == "dirs":
            v = list(v)
        p[k] = v
    r = {"recipe": VERSION}
    if note:
        r["note"] = note
    r["params"] = p
    r["safety"] = {k: float(limits[k]) for k in LIMIT_KEYS}
    return r


def dump(r: dict) -> str:
    return HEADER + yaml.safe_dump(r, sort_keys=False, allow_unicode=True, default_flow_style=None)


def load(text: str, n_sites: int = 6) -> dict:
    """YAML 글 → 검사한 레시피 dict. 틀린 키 · 값이면 ValueError (오타가 조용히 기본값으로 바뀌지 않게).
    params에서 빠진 키는 Params 기본값으로 채운다."""
    r = yaml.safe_load(text)
    if not isinstance(r, dict) or not isinstance(r.get("params"), dict):
        raise ValueError("Not a ShearRig recipe (no 'params' section)")
    if r.get("recipe", VERSION) != VERSION:
        raise ValueError(f"Unsupported recipe version {r.get('recipe')!r} (this program reads {VERSION})")
    extra = sorted(set(r) - {"recipe", "note", "params", "safety"})
    bad = sorted(set(r["params"]) - set(PARAM_KEYS))
    bad += sorted(f"safety.{k}" for k in set(r.get("safety") or {}) - set(LIMIT_KEYS))
    if extra or bad:
        raise ValueError(f"Unknown keys: {extra + bad}")
    p = make(asdict(Params()), {k: 0.0 for k in LIMIT_KEYS})["params"]    # 기본값 (레시피 단위)
    p.update(r["params"])
    for k, v in p.items():
        if k == "dirs":
            if not isinstance(v, list) or any(d not in DIRS for d in v):
                raise ValueError(f"dirs must be a list from {list(DIRS)}, got {v!r}")
        elif k == "sites":
            if not isinstance(v, list) or not v or any(type(s) is not int or not 1 <= s <= n_sites for s in v):
                raise ValueError(f"sites must be a non-empty list of numbers 1–{n_sites}, got {v!r}")
        elif k == "return_mode":
            if v not in ("lift", "pressed"):
                raise ValueError(f"return_mode must be 'lift' or 'pressed', got {v!r}")
        elif k == "repeats":
            if type(v) is not int or v < 1:
                raise ValueError(f"repeats must be an integer ≥ 1, got {v!r}")
        elif type(v) not in (int, float) or v < 0:
            raise ValueError(f"{k} must be a number ≥ 0, got {v!r}")
    out = {"params": p, "note": str(r.get("note") or "")}
    s = r.get("safety")
    if s is not None:
        if not isinstance(s, dict) or any(type(s.get(k)) not in (int, float) or s[k] <= 0 for k in LIMIT_KEYS):
            raise ValueError(f"safety needs positive {', '.join(LIMIT_KEYS)}")
        out["safety"] = {k: float(s[k]) for k in LIMIT_KEYS}
    return out


def to_params(p: dict) -> dict:
    """레시피 params (레시피 단위) → Params(**...)에 넣을 SI dict."""
    q = dict(p)
    for k in MM:
        q[k] = q[k] * 1e-3
    q["sites"] = [s - 1 for s in q["sites"]]
    return q
