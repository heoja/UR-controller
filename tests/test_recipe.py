"""레시피 저장 → 불러오기가 같은 Params가 되는지, 틀린 레시피를 거부하는지.
    .venv/Scripts/python -m tests.test_recipe
"""

from __future__ import annotations

import pathlib
import sys
from dataclasses import asdict

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from core import recipe
from core.experiment import Params


def main() -> int:
    pr = Params(f_start=0.5, f_step=0.5, f_end=3.0, f_max=4.0, f_shear=0.6, tan_max=1.5e-3, v_tan=5e-5,
                dirs=("+u", "-v"), return_mode="pressed", sites=(0, 5), repeats=3)
    lim = {"f_stop": 25.0, "f_lat": 15.0, "t_max": 0.5, "dfdt_max": 200.0}
    text = recipe.dump(recipe.make(asdict(pr), lim, note="silicone A"))
    assert "plane" not in text.split("\n", 3)[-1] and "points" not in text, "recipe must not hold jogged coordinates"
    r = recipe.load(text)
    back = Params(**recipe.to_params(r["params"]))
    for k, v in asdict(pr).items():
        w = getattr(back, k)
        same = list(v) == list(w) if isinstance(v, (tuple, list)) else v == w if isinstance(v, str) else abs(v - w) < 1e-12
        assert same, f"{k}: {v!r} → {w!r}"
    assert r["safety"] == {"f_stop": 25.0, "f_lat": 15.0, "t_max": 0.5} and r["note"] == "silicone A"

    for bad in ("params: {f_shaer: 1}",                     # 오타
                "params: {sites: [7]}", "params: {dirs: [+x]}", "params: {return_mode: slide}",
                "params: {repeats: 0}", "params: {f_shear: -1}", "params: {}\nplane: {points: []}",
                "safety: {f_stop: 25}\nparams: {}", "recipe: 2\nparams: {}", "just text"):
        try:
            recipe.load(bad)
        except ValueError:
            continue
        raise AssertionError(f"accepted a bad recipe: {bad!r}")
    assert recipe.load("params: {f_shear: 2}")["params"]["tan_max"] == 2.0, "missing keys take Params defaults"
    print("OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
