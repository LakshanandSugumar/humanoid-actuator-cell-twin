"""Process physics of the actuator: the part, and what each station measures.

Every part carries hidden attributes drawn when its kit is made (housing bore
position, bearing interference, rotor cogging, gear backlash, winding
balance...). The stations do not see these directly: they measure through a
model of the process (a force-displacement curve, a camera image, a
torque-angle curve, the motor's currents and temperature during a motion
profile), so a defect is found only where it shows up, as on a real line.

All numbers are generic and illustrative for a small rotary joint actuator
(brushless motor + 9:1 planetary stage, rated 18 Nm at the output). They are
not the specification of any real product.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

# ----------------------------------------------------------------- limits
LIMITS = {
    "insert_search_max_mm": 1.0,       # spiral search radius before giving up
    "bearing_force_n": (600.0, 1500.0),  # final press force window
    "bearing_depth_mm": (5.95, 6.05),
    "seal_force_n": (80.0, 300.0),
    "seal_depth_mm": (2.90, 3.10),
    "vis_bearing_offset_mm": 0.10,
    "vis_seal_offset_mm": 0.15,
    "screw_torque_nm": (2.0, 2.4),
    "screw_angle_deg": (20.0, 75.0),   # angle from snug (0.6 Nm) to final torque
    "screw_rundown_deg": (150.0, 380.0),
    "eol_noload_a": 1.20,
    "eol_ripple_pct": 6.0,
    "eol_backlash_arcmin": 12.0,
    "eol_temp_rise_c": 6.0,
    "eol_imbalance_pct": 5.0,
}

# process NOK codes (booked on the part, not alarms)
NOK_TEXT = {
    11: "Motor insertion: spiral search exhausted",
    12: "Motor insertion: force limit (jam)",
    21: "Bearing press-fit: force too low (loose fit)",
    22: "Bearing press-fit: force too high",
    23: "Bearing press-fit: depth out of window",
    26: "Seal press-fit: force out of window",
    27: "Seal press-fit: depth out of window",
    31: "Vision: bearing offset out of tolerance",
    32: "Vision: seal missing",
    33: "Vision: seal inverted",
    34: "Vision: seal offset out of tolerance",
    61: "EOL: no-load current too high (friction)",
    62: "EOL: torque ripple too high",
    63: "EOL: backlash too high",
    64: "EOL: winding temperature rise too high",
    65: "EOL: phase current imbalance",
    101: "MES: unknown or duplicate serial",
    102: "MES: serial scrapped",
}
for _i in range(1, 7):
    NOK_TEXT[70 + _i] = f"Screwdriving: screw {_i} out of torque/angle window"

GEAR_RATIO = 9.0
KT_MOTOR = 0.105          # Nm/A, motor side
RATED_OUT_NM = 18.0


@dataclass
class DefectRates:
    """Probabilities per part (or per screw hole). Defaults give roughly 90-93 % FPY."""
    housing_misoriented: float = 0.03   # in the tray (skipped, never picked)
    insert_burr: float = 0.004
    bearing_low_interference: float = 0.008
    seal_inverted: float = 0.006
    seal_missing: float = 0.003
    seal_overpress: float = 0.006
    bearing_cocked: float = 0.006
    magnet_defect: float = 0.012
    gear_backlash_high: float = 0.012
    winding_imbalance: float = 0.006
    thread_defect_per_hole: float = 0.002
    screw_misfeed_per_hole: float = 0.004
    dmc_unreadable: float = 0.0

    def scaled(self, k: float) -> "DefectRates":
        return DefectRates(**{f: v * k for f, v in self.__dict__.items()})


@dataclass
class Part:
    serial: str
    # hidden truth -------------------------------------------------------
    bore_offset: tuple[float, float] = (0.0, 0.0)   # mm, housing bore vs datum
    insert_misalign_mm: float = 0.15
    bearing_shift: tuple[float, float] = (0.0, 0.0)
    insert_burr: bool = False
    bearing_interference_um: float = 15.0
    seal_state: str = "ok"            # ok / inverted / missing (as presented)
    seal_overpress: bool = False
    thread_defects: dict = field(default_factory=dict)   # hole -> 'cross' | 'strip'
    misfeed_holes: set = field(default_factory=set)
    cogging_frac: float = 0.010       # cogging torque amplitude / rated motor torque
    backlash_arcmin: float = 6.0
    imbalance_pct: float = 1.0
    kt_dev: float = 0.0
    dmc_readable: bool = True
    # assembly state ------------------------------------------------------
    has_motor: bool = False
    bearing_pos: tuple[float, float] | None = None   # mm offset of the pressed bearing
    bearing_depth: float = 0.0
    seal_pos: tuple[float, float] | None = None
    seal_depth: float = 0.0
    seal_present: str = "none"        # none / ok / inverted
    has_cover: bool = False
    screws_ok: list = field(default_factory=lambda: [False] * 6)
    reworked: int = 0

    @property
    def stage(self) -> str:
        if all(self.screws_ok):
            return "screwed"
        if self.has_cover:
            return "cover"
        if self.seal_present != "none":
            return "seal"
        if self.bearing_pos is not None:
            return "bearing"
        if self.has_motor:
            return "motor"
        return "housing"


def make_part(serial: str, rng: np.random.Generator, rates: DefectRates) -> Part:
    p = Part(serial=serial)
    p.bore_offset = (float(rng.normal(0, 0.05)), float(rng.normal(0, 0.05)))
    if rng.random() < rates.bearing_cocked:   # enters skewed and seats off-centre
        a = rng.uniform(0, 2 * math.pi)
        p.bearing_shift = (0.16 * math.cos(a), 0.16 * math.sin(a))
    p.insert_misalign_mm = float(abs(rng.normal(0.18, 0.08)))
    p.insert_burr = rng.random() < rates.insert_burr
    p.bearing_interference_um = float(rng.normal(15.0, 2.0))
    if rng.random() < rates.bearing_low_interference:
        p.bearing_interference_um = float(rng.uniform(3.0, 5.0))
    r = rng.random()
    if r < rates.seal_missing:
        p.seal_state = "missing"
    elif r < rates.seal_missing + rates.seal_inverted:
        p.seal_state = "inverted"
    p.seal_overpress = rng.random() < rates.seal_overpress
    for h in range(1, 7):
        if rng.random() < rates.thread_defect_per_hole:
            p.thread_defects[h] = "cross" if rng.random() < 0.5 else "strip"
        if rng.random() < rates.screw_misfeed_per_hole:
            p.misfeed_holes.add(h)
    p.cogging_frac = float(abs(rng.normal(0.005, 0.001)))
    if rng.random() < rates.magnet_defect:
        p.cogging_frac = float(rng.uniform(0.035, 0.06))
    p.backlash_arcmin = float(rng.normal(6.0, 1.2))
    if rng.random() < rates.gear_backlash_high:
        p.backlash_arcmin = float(rng.uniform(15.0, 24.0))
    p.imbalance_pct = float(abs(rng.normal(1.0, 0.6)))
    if rng.random() < rates.winding_imbalance:
        p.imbalance_pct = float(rng.uniform(7.0, 12.0))
    p.kt_dev = float(rng.normal(0.0, 0.015))
    p.dmc_readable = rng.random() >= rates.dmc_unreadable
    return p


# ===================================================== robot force processes
def insertion(part: Part, rng: np.random.Generator) -> tuple[int, float, dict]:
    """Force-guided insertion of the motor-gear unit into the housing.

    The robot moves down until the F/T sensor sees contact (> 15 N) before the
    expected depth, then runs an Archimedean spiral search (pitch 0.1 mm) with
    a 20 N downforce until the chamfer catches (lateral error inside the
    0.03 mm clearance). Returns (code, duration_s, data)."""
    e = part.insert_misalign_mm
    pitch, clearance = 0.10, 0.03
    turns = max(0.0, (e - clearance) / pitch)
    search_s = 0.25 * turns
    data = {"misalign_mm": round(e, 3), "search_turns": round(turns, 2)}
    if part.insert_burr:
        data["peak_force_n"] = 180.0
        return 12, 1.2, data
    if e > LIMITS["insert_search_max_mm"]:
        data["peak_force_n"] = 25.0
        return 11, 0.35 * LIMITS["insert_search_max_mm"] / pitch, data
    data["peak_force_n"] = round(float(rng.normal(38, 4)), 1)
    part.has_motor = True
    return 0, 0.8 + search_s, data


def press_curve(kind: str, part: Part, rng: np.random.Generator) -> tuple[int, dict]:
    """Press-fit with the robot's F/T sensor: force over displacement.

    Bearing: interference fit, force grows with the engaged length, then a
    steep rise when the outer ring meets the housing shoulder; the robot stops
    on a force threshold above the press force, so the final depth is the
    shoulder. Seal: lip compression then a soft stop on the seal seat."""
    if kind == "bearing":
        depth_nom, entry = 6.0, 0.6
        k = 1100.0 * part.bearing_interference_um / 15.0 / (depth_nom - entry)
        f_lo, f_hi = LIMITS["bearing_force_n"]
        d_lo, d_hi = LIMITS["bearing_depth_mm"]
        stop_force = 1.45 * f_hi
        shoulder_k = 60000.0
    else:
        depth_nom = 3.3 if part.seal_overpress else 3.0
        entry = 0.4
        k = 160.0 / (3.0 - entry)
        f_lo, f_hi = LIMITS["seal_force_n"]
        d_lo, d_hi = LIMITS["seal_depth_mm"]
        stop_force = 450.0
        shoulder_k = 6000.0
    xs = np.linspace(0.0, depth_nom + 0.2, 160)
    f = np.where(xs < entry, 2.0, k * (xs - entry))
    f = f + np.where(xs > depth_nom, shoulder_k * (xs - depth_nom), 0.0)
    f = f + rng.normal(0, 0.01 * max(f_hi, 100.0) / 10, xs.size)
    f = np.maximum(f, 0.0)
    stop = int(np.argmax(f >= stop_force)) if np.any(f >= stop_force) else xs.size - 1
    xs, f = xs[: stop + 1], f[: stop + 1]
    final_depth = float(xs[-1])
    # press force = force just before the shoulder
    i_press = int(np.searchsorted(xs, depth_nom - 0.05))
    i_press = min(i_press, xs.size - 1)
    press_force = float(f[i_press])
    if kind == "bearing":
        code = 0
        if press_force < f_lo:
            code = 21
        elif press_force > f_hi:
            code = 22
        elif not d_lo <= final_depth <= d_hi:
            code = 23
    else:
        code = 0
        if part.seal_state == "missing":
            press_force = float(f[min(i_press, xs.size - 1)] * 0.05)
        if not f_lo <= press_force <= f_hi:
            code = 26
        elif not d_lo <= final_depth <= d_hi:
            code = 27
    data = {
        "press_force_n": round(press_force, 1),
        "final_depth_mm": round(final_depth, 3),
        "window_force_n": [f_lo, f_hi],
        "window_depth_mm": [d_lo, d_hi],
        "curve": [[round(float(a), 3), round(float(b), 1)] for a, b in zip(xs[::2], f[::2])],
    }
    if kind == "bearing":
        jitter = rng.normal(0, 0.015, 2)
        part.bearing_pos = (part.bore_offset[0] + part.bearing_shift[0] + float(jitter[0]),
                            part.bore_offset[1] + part.bearing_shift[1] + float(jitter[1]))
        part.bearing_depth = final_depth
    else:
        jitter = rng.normal(0, 0.03, 2)
        part.seal_pos = (part.bore_offset[0] + float(jitter[0]), part.bore_offset[1] + float(jitter[1]))
        part.seal_depth = final_depth
        part.seal_present = "none" if part.seal_state == "missing" else ("inverted" if part.seal_state == "inverted" else "ok")
    return code, data


# ================================================================== vision
MM_PER_PX = 0.25
IMG = 200
R_BORE, R_BEARING_OUT, R_BEARING_IN = 21.2, 20.0, 12.5   # mm
R_SEAL_OUT, R_SEAL_IN = 12.0, 7.5


def render_image(part: Part, rng: np.random.Generator) -> np.ndarray:
    """Top view of the housing after press-fit: 200 x 200 px, 0.25 mm/px.
    Dark housing, bright bearing ring (with a dark gap to the bore), dark
    rubber seal with a bright lip ring whose radius shows its orientation."""
    c = (IMG - 1) / 2.0
    yy, xx = np.mgrid[0:IMG, 0:IMG].astype(float)
    X = (xx - c) * MM_PER_PX
    Y = (yy - c) * MM_PER_PX

    def ring(cx, cy, r_out, r_in):
        r = np.hypot(X - cx, Y - cy)
        a = np.clip(0.5 + (r_out - r) / MM_PER_PX, 0, 1)
        b = np.clip(0.5 + (r_in - r) / MM_PER_PX, 0, 1)
        return a - b

    img = np.full((IMG, IMG), 70.0)
    bx, by = part.bore_offset
    img -= 45 * ring(bx, by, R_BORE, 0)                 # bore: dark recess
    if part.bearing_pos is not None:
        ox, oy = part.bearing_pos
        img += 150 * ring(ox, oy, R_BEARING_OUT, R_BEARING_IN)
        img += 40 * ring(ox, oy, R_BEARING_IN, 0)
    if part.seal_present != "none" and part.seal_pos is not None:
        sx, sy = part.seal_pos
        img -= 60 * ring(sx, sy, R_SEAL_OUT, R_SEAL_IN)
        lip = 9.0 if part.seal_present == "ok" else 11.0
        img += 120 * ring(sx, sy, lip + 0.35, lip - 0.35)
    img += rng.normal(0, 4.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def _fit_circle(pts: np.ndarray) -> tuple[float, float, float]:
    x, y = pts[:, 0], pts[:, 1]
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = sol[0] / 2, sol[1] / 2
    r = math.sqrt(max(sol[2] + cx * cx + cy * cy, 0.0))
    return cx, cy, r


def _edge_points(img: np.ndarray, r_lo: float, r_hi: float, rising: bool, n_rays: int = 90) -> np.ndarray:
    """Sub-pixel edge along rays from the image centre (the fixture datum),
    searching radii r_lo..r_hi mm for the strongest rising/falling step."""
    c = (IMG - 1) / 2.0
    pts = []
    rs = np.arange(r_lo, r_hi, MM_PER_PX / 4)
    f = img.astype(float)
    for k in range(n_rays):
        a = 2 * math.pi * k / n_rays
        px = c + rs * math.cos(a) / MM_PER_PX
        py = c + rs * math.sin(a) / MM_PER_PX
        x0 = np.clip(np.floor(px).astype(int), 0, IMG - 2)
        y0 = np.clip(np.floor(py).astype(int), 0, IMG - 2)
        fx, fy = px - x0, py - y0
        v = (f[y0, x0] * (1 - fx) * (1 - fy) + f[y0, x0 + 1] * fx * (1 - fy)
             + f[y0 + 1, x0] * (1 - fx) * fy + f[y0 + 1, x0 + 1] * fx * fy)
        v = np.convolve(v, np.ones(5) / 5, mode="same")
        g = np.gradient(v)
        g = g if rising else -g
        i = int(np.argmax(g[3:-3])) + 3
        if g[i] < 3:
            continue
        r = rs[i]
        pts.append((r * math.cos(a), r * math.sin(a)))
    return np.array(pts)


def inspect(img: np.ndarray) -> tuple[int, dict]:
    """Classical measurement: circle fits on radial edges.
    Bearing offset = bearing outer edge centre vs housing bore centre."""
    bore = _edge_points(img, R_BORE - 1.2, R_BORE + 1.2, rising=True)
    bear = _edge_points(img, R_BEARING_OUT - 1.0, R_BEARING_OUT + 0.8, rising=False)
    res: dict = {}
    if len(bore) < 20 or len(bear) < 20:
        return 31, {"error": "edges not found"}
    bcx, bcy, _ = _fit_circle(bore)
    ocx, ocy, orr = _fit_circle(bear)
    off_b = math.hypot(ocx - bcx, ocy - bcy)
    res["bearing_offset_mm"] = round(off_b, 3)
    res["bearing_dx_mm"] = round(ocx - bcx, 3)
    res["bearing_dy_mm"] = round(ocy - bcy, 3)
    # seal: mean grey in the rubber annulus, then where the lip ring is
    c = (IMG - 1) / 2.0
    yy, xx = np.mgrid[0:IMG, 0:IMG]
    r = np.hypot((xx - c) * MM_PER_PX - ocx, (yy - c) * MM_PER_PX - ocy)
    rubber = img[(r > 7.8) & (r < 8.4)].mean()
    lip_ok = img[(r > 8.7) & (r < 9.3)].mean()
    lip_inv = img[(r > 10.7) & (r < 11.3)].mean()
    face = img[(r > 9.8) & (r < 10.3)].mean()
    res["seal_grey"] = round(float(rubber), 1)
    if rubber > 35:
        res["seal"] = "missing"
        return 32, res
    if lip_inv > lip_ok + 25:
        res["seal"] = "inverted"
        return 33, res
    res["seal"] = "ok"
    lip = _edge_points(img, 8.2, 9.0, rising=True)
    if len(lip) >= 20:
        scx, scy, _ = _fit_circle(lip)
        res["seal_offset_mm"] = round(math.hypot(scx - bcx, scy - bcy), 3)
    else:
        res["seal_offset_mm"] = None
    del face
    if off_b > LIMITS["vis_bearing_offset_mm"]:
        return 31, res
    if res["seal_offset_mm"] is not None and res["seal_offset_mm"] > LIMITS["vis_seal_offset_mm"]:
        return 34, res
    return 0, res


# =========================================================== screwdriving
def tighten(part: Part, hole: int, rng: np.random.Generator, refeed: bool = False) -> tuple[bool, dict]:
    """Torque-angle tightening of one M4 screw, stop at 2.2 Nm.
    Monitored: final torque window, angle from snug (0.6 Nm) to final torque,
    total rundown angle. Returns (ok, data incl. a decimated curve)."""
    tq_target, snug = 2.2, 0.6
    t_lo, t_hi = LIMITS["screw_torque_nm"]
    a_lo, a_hi = LIMITS["screw_angle_deg"]
    r_lo, r_hi = LIMITS["screw_rundown_deg"]
    defect = part.thread_defects.get(hole)
    misfeed = hole in part.misfeed_holes and not refeed
    a_snug = float(rng.normal(240, 12))
    prevailing = 0.10
    rate = float(rng.normal(0.034, 0.002))   # Nm/deg after snug
    ang = np.arange(0.0, 480.0, 2.0)
    tq = np.full_like(ang, prevailing) + rng.normal(0, 0.01, ang.size)
    if misfeed:
        tq = np.abs(rng.normal(0.02, 0.01, ang.size))   # no screw: spindle spins free
    elif defect == "cross":
        a_snug = float(rng.uniform(40, 80))
        tq = np.where(ang < a_snug, 0.5 + ang / a_snug * 0.3, 0.8 + 0.06 * (ang - a_snug))
    elif defect == "strip":
        peak = a_snug + 30
        tq = np.where(ang < a_snug, prevailing, np.where(ang < peak, snug + rate * (ang - a_snug),
                      np.maximum(0.3, snug + rate * 30 - 0.03 * (ang - peak))))
    else:
        tq = np.where(ang < a_snug, tq, snug + rate * (ang - a_snug))
    tq = tq + rng.normal(0, 0.01, ang.size)
    # controller: stop at target torque or at the angle limit
    hit = np.nonzero(tq >= tq_target)[0]
    stop = int(hit[0]) if hit.size else ang.size - 1
    final_t = float(tq[stop])
    final_a = float(ang[stop])
    snug_i = np.nonzero(tq >= snug)[0]
    a_from_snug = float(final_a - ang[snug_i[0]]) if snug_i.size else 0.0
    ok = (t_lo <= final_t <= t_hi and a_lo <= a_from_snug <= a_hi and r_lo <= final_a <= r_hi)
    reason = "ok"
    if misfeed:
        reason = "no screw (misfeed)"
    elif not ok:
        reason = {"cross": "cross thread", "strip": "stripped thread"}.get(defect or "", "out of window")
    data = {"hole": hole, "torque_nm": round(final_t, 3), "angle_deg": round(a_from_snug, 1),
            "rundown_deg": round(final_a, 1), "ok": bool(ok), "reason": reason,
            "curve": [[float(a), round(float(t), 3)] for a, t in zip(ang[: stop + 1:4], tq[: stop + 1:4])]}
    return ok, data


# =========================================================== end-of-line test
@dataclass
class EolResult:
    code: int
    values: dict
    trace: dict


def eol_test(part: Part, rng: np.random.Generator, t_amb: float = 24.0) -> EolResult:
    """Motion profile on the test bench (load motor + torque sensor + output
    encoder + brake), 12 s:

      0-2 s   no-load run at 60 rpm output, both directions: current -> friction
      2-6 s   10 Nm load at 10 rpm: torque sensor -> torque ripple (cogging +
              gear mesh), phase currents -> imbalance, Iq -> Kt check
      6-8 s   output braked, +-1 Nm motor torque sweep: input angle -> backlash
      8-12 s  15 A heat run: winding temperature by resistance -> rise

    The motor and gear model uses the part's hidden attributes, including what
    upstream stations did to it (an over-pressed seal adds friction)."""
    fs = 200
    t = np.arange(0, 12.0, 1 / fs)
    n = t.size
    kt = KT_MOTOR * (1 + part.kt_dev)
    fric_motor = 0.045 + (0.11 if part.seal_overpress else 0.03) + rng.normal(0, 0.004)
    if not part.has_cover:
        fric_motor += 0.0
    torque_out = np.zeros(n)
    iq = np.zeros(n)
    theta_in = np.zeros(n)
    temp = np.full(n, t_amb)
    # phase 1: no load
    m1 = t < 2.0
    sign = np.where(t < 1.0, 1.0, -1.0)
    iq[m1] = (sign[m1] * fric_motor / kt) + rng.normal(0, 0.02, m1.sum())
    noload_a = float(np.mean(np.abs(iq[m1])))
    # phase 2: load 10 Nm at 10 rpm output
    m2 = (t >= 2.0) & (t < 6.0)
    out_angle = 2 * np.pi * (10 / 60) * (t[m2] - 2.0)
    mot_angle = out_angle * GEAR_RATIO
    load = 10.0
    cog = part.cogging_frac * (RATED_OUT_NM / GEAR_RATIO) * GEAR_RATIO   # seen at the output
    ripple_sig = (cog * np.sin(84 * mot_angle / 14)       # slot/pole cogging harmonic
                  + 0.002 * load * np.sin(3 * 19 * out_angle)   # planet gear mesh
                  + 0.0015 * load * np.sin(mot_angle))
    torque_out[m2] = load + ripple_sig + rng.normal(0, 0.02, m2.sum())
    eff = 0.92
    iq[m2] = (load / (GEAR_RATIO * eff) + fric_motor) / kt + rng.normal(0, 0.03, m2.sum())
    tq_seg = torque_out[m2]
    ripple_pct = float((np.percentile(tq_seg, 99.5) - np.percentile(tq_seg, 0.5)) / np.mean(tq_seg) * 100)
    i_rms = float(np.mean(iq[m2])) / math.sqrt(2)
    phases = np.array([1.0, 1.0 - part.imbalance_pct / 200, 1.0 + part.imbalance_pct / 200]) * i_rms
    phases = phases * (1 + rng.normal(0, 0.002, 3))
    imbalance = float((phases.max() - phases.min()) / phases.mean() * 100)
    kt_meas = float(load / (GEAR_RATIO * eff) / (np.mean(iq[m2]) - fric_motor / kt) )
    # phase 3: backlash (output braked)
    m3 = (t >= 6.0) & (t < 8.0)
    sweep = np.sin(2 * np.pi * 1.0 * (t[m3] - 6.0))
    bl_rad_in = part.backlash_arcmin / 60 * math.pi / 180 * GEAR_RATIO
    theta_in[m3] = np.where(sweep >= 0, 0.5, -0.5) * bl_rad_in + 0.002 * sweep + rng.normal(0, 0.0002, m3.sum())
    iq[m3] = 1.0 / kt * sweep / GEAR_RATIO
    backlash = float((np.percentile(theta_in[m3], 99) - np.percentile(theta_in[m3], 1)) / GEAR_RATIO * 180 / math.pi * 60)
    # phase 4: heat run
    m4 = t >= 8.0
    r_ph = 0.15 * (1 + part.imbalance_pct / 100 * 1.5)
    p_loss = 1.5 * 15.0 ** 2 * r_ph + fric_motor * 2 * np.pi * 10
    c_th, r_th = 60.0, 1.8
    tt = t[m4] - 8.0
    temp[m4] = t_amb + p_loss * r_th * (1 - np.exp(-tt / (r_th * c_th)))
    iq[m4] = 15.0 + rng.normal(0, 0.05, m4.sum())
    temp = temp + rng.normal(0, 0.03, n)
    temp_rise = float(temp[-20:].mean() - temp[m4][:20].mean())

    vals = {
        "noload_current_a": round(noload_a, 3),
        "ripple_pct": round(ripple_pct, 2),
        "backlash_arcmin": round(backlash, 2),
        "temp_rise_c": round(temp_rise, 2),
        "imbalance_pct": round(imbalance, 2),
        "kt_nm_per_a": round(kt_meas, 4),
    }
    code = 0
    if noload_a > LIMITS["eol_noload_a"]:
        code = 61
    elif ripple_pct > LIMITS["eol_ripple_pct"]:
        code = 62
    elif backlash > LIMITS["eol_backlash_arcmin"]:
        code = 63
    elif temp_rise > LIMITS["eol_temp_rise_c"]:
        code = 64
    elif imbalance > LIMITS["eol_imbalance_pct"]:
        code = 65
    k = 8
    trace = {"t": [round(float(x), 3) for x in t[::k]],
             "torque_out": [round(float(x), 3) for x in torque_out[::k]],
             "iq": [round(float(x), 3) for x in iq[::k]],
             "theta_in": [round(float(x), 5) for x in theta_in[::k]],
             "temp": [round(float(x), 2) for x in temp[::k]]}
    return EolResult(code, vals, trace)
