"""Station process models: each defect must be found where it shows up."""

import numpy as np
import pytest

from plant import process as proc


@pytest.fixture
def rng():
    return np.random.default_rng(7)


def good_part(rng):
    return proc.make_part("T-1", rng, proc.DefectRates().scaled(0.0))


def assemble(p, rng):
    assert proc.insertion(p, rng)[0] == 0
    assert proc.press_curve("bearing", p, rng)[0] == 0
    assert proc.press_curve("seal", p, rng)[0] == 0
    p.has_cover = True


def test_nominal_part_passes_everything(rng):
    for _ in range(20):
        p = good_part(rng)
        assemble(p, rng)
        code, res = proc.inspect(proc.render_image(p, rng))
        assert code == 0, res
        assert all(proc.tighten(p, h, rng)[0] for h in range(1, 7))
        assert proc.eol_test(p, rng).code == 0


def test_vision_measures_bearing_offset(rng):
    for dx, dy in [(0.0, 0.0), (0.06, -0.03), (0.12, 0.05), (-0.2, 0.0)]:
        p = good_part(rng)
        assemble(p, rng)
        p.bearing_pos = (p.bore_offset[0] + dx, p.bore_offset[1] + dy)
        p.seal_pos = p.bearing_pos
        code, res = proc.inspect(proc.render_image(p, rng))
        assert abs(res["bearing_offset_mm"] - np.hypot(dx, dy)) < 0.03, res
        assert (code == 31) == (np.hypot(dx, dy) > 0.10 + 0.02) or abs(np.hypot(dx, dy) - 0.10) < 0.03


@pytest.mark.parametrize("state,code", [("missing", 32), ("inverted", 33)])
def test_vision_finds_seal_problems(rng, state, code):
    p = good_part(rng)
    p.seal_state = state
    proc.insertion(p, rng)
    proc.press_curve("bearing", p, rng)
    proc.press_curve("seal", p, rng)
    assert proc.inspect(proc.render_image(p, rng))[0] == code


def test_press_fit_monitoring(rng):
    p = good_part(rng)
    p.bearing_interference_um = 4.0
    code, data = proc.press_curve("bearing", p, rng)
    assert code == 21 and data["press_force_n"] < 600
    p = good_part(rng)
    p.seal_overpress = True
    assert proc.press_curve("seal", p, rng)[0] == 27


def test_spiral_search_and_jam(rng):
    p = good_part(rng)
    p.insert_misalign_mm = 0.6
    code, dur, data = proc.insertion(p, rng)
    assert code == 0 and data["search_turns"] > 5 and dur > 1.5
    p = good_part(rng)
    p.insert_misalign_mm = 1.4
    assert proc.insertion(p, rng)[0] == 11
    p = good_part(rng)
    p.insert_burr = True
    assert proc.insertion(p, rng)[0] == 12


@pytest.mark.parametrize("defect", ["cross", "strip"])
def test_screw_thread_defects(rng, defect):
    p = good_part(rng)
    assemble(p, rng)
    p.thread_defects[3] = defect
    ok, data = proc.tighten(p, 3, rng)
    assert not ok and ("cross" in data["reason"] or "strip" in data["reason"])


def test_misfeed_is_fixed_by_refeed(rng):
    p = good_part(rng)
    assemble(p, rng)
    p.misfeed_holes.add(2)
    assert not proc.tighten(p, 2, rng)[0]
    assert proc.tighten(p, 2, rng, refeed=True)[0]


@pytest.mark.parametrize("attr,value,code", [
    ("seal_overpress", True, 61), ("cogging_frac", 0.05, 62), ("backlash_arcmin", 20.0, 63),
    ("imbalance_pct", 9.0, 65)])
def test_eol_grades(rng, attr, value, code):
    p = good_part(rng)
    assemble(p, rng)
    setattr(p, attr, value)
    r = proc.eol_test(p, rng)
    assert r.code == code, r.values
