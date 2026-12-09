"""Generic 6-axis industrial robot with a force/torque sensor, as the cell sees it.

* Kinematics: standard DH chain of a generic ~0.9 m reach 6-axis arm.
  Taught points are Cartesian TCP positions with the tool pointing down;
  they are converted to joint positions once with a damped least-squares IK.
* Motion: point-to-point moves in joint space with a smooth (cosine) profile,
  scaled every tick by the safety state: 100 %, safely limited speed
  (TCP <= 250 mm/s), or a ramp to standstill (protective stop SS2 / E-stop).
* Jobs: the PLC selects a job number and starts it (fieldbus handshake); the
  controller runs the job's segments and reports done + a result code. The
  force processes (search, press-fit) are delegated to plant.process.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

# a, alpha, d, theta offset (standard DH)
DH = [
    (0.025, -math.pi / 2, 0.40, 0.0),
    (0.455, 0.0, 0.0, -math.pi / 2),
    (0.035, -math.pi / 2, 0.0, 0.0),
    (0.0, math.pi / 2, 0.42, 0.0),
    (0.0, -math.pi / 2, 0.0, 0.0),
    (0.0, 0.0, 0.20, 0.0),          # flange 0.08 + gripper/F-T sensor 0.12
]
JOINT_SPEED = np.radians([180, 180, 200, 360, 360, 450]) * 0.9   # programmed at 90 %
SLS_SPEED = 0.25          # m/s
DIAL_CENTER = np.array([0.62, 0.0])
CLEAR_RADIUS = 0.42       # TCP further than this from the dial centre = clear of the dial


def _dh(a, alpha, d, theta):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])


def fk(q) -> list[np.ndarray]:
    """Frames of all joints; the last one is the TCP."""
    T = np.eye(4)
    out = []
    for (a, al, d, off), qi in zip(DH, q):
        T = T @ _dh(a, al, d, qi + off)
        out.append(T)
    return out


def ik(target_xyz, q0=None, iters=200) -> np.ndarray:
    """Position + tool-down orientation, damped least squares from a seed."""
    q = np.array(q0 if q0 is not None else [0.0, -0.3, 0.6, 0.0, 1.2, 0.0], float)
    q[0] = math.atan2(target_xyz[1], target_xyz[0])
    tgt = np.array(target_xyz, float)

    def err(qq):
        T = fk(qq)[-1]
        return np.concatenate([tgt - T[:3, 3], 0.3 * (np.array([0, 0, -1.0]) - T[:3, 2])])

    for _ in range(iters):
        e = err(q)
        if np.linalg.norm(e) < 1e-6:
            break
        J = np.zeros((6, 6))
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = 1e-6
            J[:, j] = (err(q + dq) - e) / -1e-6
        q = q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
    return q


# ------------------------------------------------------------- cell layout (m)
P1 = (0.403, 0.125)
P2 = (0.403, -0.125)
TRAY_X = (-0.05, 0.05, 0.15)
HOUSING_Y = (0.40, 0.48)
MOTOR_Y = (0.58, 0.66)
REWORK_NEST = (-0.17, 0.45)
BEARING_FDR = (-0.25, -0.30)
SEAL_FDR = (-0.05, -0.42)
Z_ABOVE, Z_WORK = 0.32, 0.13
INFEED_ZONE_Y = 0.32      # safe zone: TCP y beyond this = in the tray/drawer zone


def tray_xy(kind: str, nest: int) -> tuple[float, float]:
    i = nest - 1
    ys = HOUSING_Y if kind == "housing" else MOTOR_Y
    return TRAY_X[i % 3], ys[i // 3]


def _points() -> dict[str, tuple[float, float, float]]:
    pts = {"HOME": (0.15, -0.30, 0.55), "PARK": (0.10, 0.15, 0.50)}
    for n in range(1, 7):
        for kind in ("housing", "motor"):
            x, y = tray_xy(kind, n)
            pts[f"{kind}{n}_UP"] = (x, y, Z_ABOVE)
            pts[f"{kind}{n}"] = (x, y, Z_WORK - 0.03)
    for name, (x, y) in {"P1": P1, "P2": P2, "RWK": REWORK_NEST, "BRG": BEARING_FDR, "SEAL": SEAL_FDR}.items():
        pts[f"{name}_UP"] = (x, y, Z_ABOVE)
        pts[name] = (x, y, Z_WORK)
    return pts


POINTS = _points()
_Q_CACHE: dict[str, np.ndarray] = {}


def q_of(name: str) -> np.ndarray:
    if name not in _Q_CACHE:
        seed = _Q_CACHE.get("HOME")
        _Q_CACHE[name] = ik(POINTS[name], seed)
    return _Q_CACHE[name]


def teach_all() -> None:
    q_of("HOME")
    for k in POINTS:
        q_of(k)


# ---------------------------------------------------------------- the robot
@dataclass
class Segment:
    kind: str                 # move / grip / release / process / wait
    target: str = ""
    duration: float = 0.0
    action: str = ""          # for process/grip: what happens in the plant


def job_segments(job: int, param: int) -> list[Segment]:
    def pick(src: str, what: str) -> list[Segment]:
        return [Segment("move", f"{src}_UP"), Segment("move", src, 0.28), Segment("grip", action=what, duration=0.3),
                Segment("move", f"{src}_UP", 0.28)]

    def place_at(dst: str, process: str, action: str) -> list[Segment]:
        return [Segment("move", f"{dst}_UP"), Segment("move", dst, 0.28),
                Segment("process", action=process) if process else Segment("wait", duration=0.05),
                Segment("release", action=action, duration=0.25), Segment("move", f"{dst}_UP", 0.28)]

    if job == 1:
        return pick(f"housing{param}", "housing") + place_at("P1", "", "place_housing")
    if job == 2:
        return pick("RWK", "rework") + place_at("P1", "", "place_housing")
    if job == 3:
        return pick(f"motor{param}", "motor") + place_at("P2", "insert", "release_motor")
    if job == 4:
        return pick("BRG", "bearing") + place_at("P2", "press_bearing", "release_tool")
    if job == 5:
        return pick("SEAL", "seal") + place_at("P2", "press_seal", "release_tool")
    if job == 9:
        return [Segment("move", "HOME")]
    return []


@dataclass
class Robot:
    q: np.ndarray = field(default_factory=lambda: q_of("HOME").copy())
    job: int = 0
    param: int = 0
    busy: bool = False
    done: bool = False
    result: int = 0
    fault: bool = False
    holding: object = None
    segs: list = field(default_factory=list)
    seg_i: int = 0
    seg_t: float = 0.0
    seg_dur: float = 0.0
    q_from: np.ndarray | None = None
    q_to: np.ndarray | None = None
    scale: float = 1.0
    sls_active: bool = False
    tcp_speed: float = 0.0
    still_s: float = 0.0
    tcp: np.ndarray = field(default_factory=lambda: np.zeros(3))
    elbow: np.ndarray = field(default_factory=lambda: np.zeros(3))
    last_tcp: np.ndarray | None = None
    ignore_sls: bool = False      # fault injection: safety config error
    process_log: list = field(default_factory=list)
    acted: bool = False

    def __post_init__(self):
        self._update_points()

    def _update_points(self):
        fr = fk(self.q)
        self.tcp = fr[-1][:3, 3].copy()
        self.elbow = fr[2][:3, 3].copy()

    # ---- derived signals
    @property
    def in_home(self) -> bool:
        return float(np.max(np.abs(self.q - q_of("HOME")))) < 0.01

    @property
    def clear_of_dial(self) -> bool:
        return float(np.hypot(*(self.tcp[:2] - DIAL_CENTER))) > CLEAR_RADIUS or self.tcp[2] > 0.45

    @property
    def in_infeed_zone(self) -> bool:
        return bool(self.tcp[1] > INFEED_ZONE_Y and self.tcp[2] < 0.40)

    def start(self, job: int, param: int) -> None:
        self.job, self.param = job, param
        self.segs = job_segments(job, param)
        self.seg_i = 0
        self.busy, self.done, self.result = True, False, 0
        self._begin_segment()

    def _begin_segment(self) -> None:
        self.seg_t = 0.0
        self.acted = False
        if self.seg_i >= len(self.segs):
            self.busy, self.done = False, True
            return
        s = self.segs[self.seg_i]
        if s.kind == "move":
            self.q_from = self.q.copy()
            self.q_to = q_of(s.target)
            dq = np.abs(self.q_to - self.q_from)
            self.seg_dur = max(s.duration, float(np.max(dq / JOINT_SPEED)) * 1.15, 0.15)
        else:
            self.seg_dur = s.duration

    def step(self, dt: float, estop_ok: bool, prot_ok: bool, sls_req: bool, plant) -> None:
        # speed scaling by the safety state (ramped like a real controller)
        self.sls_active = sls_req and not self.ignore_sls
        if not estop_ok:
            target, ramp = 0.0, dt / 0.15
        elif not prot_ok:
            target, ramp = 0.0, dt / 0.30
        else:
            target, ramp = 1.0, dt / 0.40
        if self.scale < target:
            self.scale = min(target, self.scale + ramp)
        else:
            self.scale = max(target, self.scale - ramp)

        if self.busy and self.seg_i < len(self.segs):
            s = self.segs[self.seg_i]
            k = self.scale
            if s.kind == "move" and self.sls_active and self.seg_dur > 0:
                # nominal TCP speed at this point of the move -> cap at SLS
                u0 = min(1.0, self.seg_t / self.seg_dur)
                u1 = min(1.0, u0 + 0.01)
                p0 = fk(self._interp(u0))[-1][:3, 3]
                p1 = fk(self._interp(u1))[-1][:3, 3]
                v_nom = float(np.linalg.norm(p1 - p0)) / (0.01 * self.seg_dur)
                if v_nom > 1e-6:
                    k = min(k, 0.95 * SLS_SPEED / v_nom)
            if s.kind in ("process", "grip", "release") and not self.acted:
                if k < 0.5:
                    k = 0.0
                else:
                    self._do_action(s, plant)
                    self.acted = True
            self.seg_t += dt * k
            if s.kind == "move":
                self.q = self._interp(min(1.0, self.seg_t / self.seg_dur))
            if self.seg_t >= self.seg_dur:
                self.seg_i += 1
                if self.result in (41, 51):      # lost / missing part: abort the job
                    self.seg_i = len(self.segs)
                self._begin_segment()
        self._update_points()
        if self.last_tcp is not None:
            self.tcp_speed = float(np.linalg.norm(self.tcp - self.last_tcp)) / dt
        self.last_tcp = self.tcp.copy()
        self.still_s = self.still_s + dt if self.tcp_speed < 0.001 else 0.0

    def _interp(self, u: float) -> np.ndarray:
        s = 0.5 - 0.5 * math.cos(math.pi * u)
        return self.q_from + (self.q_to - self.q_from) * s

    def _do_action(self, s: Segment, plant) -> None:
        if s.kind == "grip":
            ok = plant.robot_pick(s.action, self.param)
            if not ok:
                self.result = 51
            elif plant.consume_fault("robot_drop"):
                self.holding = None
                self.result = 41
        elif s.kind == "process":
            code, dur = plant.robot_process(s.action)
            if code and not self.result:
                self.result = code
            self.seg_dur = dur
        elif s.kind == "release":
            plant.robot_release(s.action)
