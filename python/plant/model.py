"""I/O-level plant model of the actuator assembly and test cell.

The plant reads the PLC outputs (plant/io_map.py names), moves its
actuators and devices for one time step, and produces the PLC inputs. Smart
devices (robot controller, DMC reader, vision system, screwdriving system,
EOL tester) are modelled at their fieldbus interface: they take a start
signal, run their own process (plant/process.py), report done + result, and
send their detailed results to the MES/traceability service directly, as such
devices do on a real line.

A simulated operator walks the floor in front of the cell (loads trays,
reworks rejects), so the light curtain and the laser scanner see a person,
and the HMI can inject faults into any device.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import process as proc
from .io_map import INPUTS
from .robot import DIAL_CENTER, Robot, teach_all

STAR = [1, 4, 2, 5, 3, 6]          # screw tightening order (star pattern, 6 holes)
POS_ANGLE = {1: 150, 2: 210, 3: 270, 4: 330, 5: 30, 6: 90}   # station positions on the dial (deg)
DIAL_R = 0.25

# floor layout for the operator / scanner (m, robot base = origin)
BENCH = (1.75, 1.55)
DRAWER_LOAD = (0.10, 1.05)
REJECT_END = (1.25, 1.05)
COVER_MAG = (1.30, -0.45)   # cover magazine is loaded from outside the fence
WALK_IN = (0.38, 0.62)
LIGHT_CURTAIN_Y = 0.80
DRAWER_TRAVEL = 0.60


@dataclass
class PlantConfig:
    seed: int = 1
    rates: proc.DefectRates = field(default_factory=proc.DefectRates)
    auto_operator: bool = True
    downstream_takt_s: float = 10.0     # good outfeed emptied by the next process
    rework_time_s: float = 20.0
    rework_success: float = 0.85


class Cyl:
    """Pneumatic cylinder, single solenoid, closed centre without air."""

    def __init__(self, name: str, t_ext: float = 0.35, t_ret: float = 0.35, pos: float = 0.0):
        self.name, self.t_ext, self.t_ret, self.pos = name, t_ext, t_ret, pos
        self.cmd = False
        self.stuck = False

    def step(self, dt: float, air: bool) -> None:
        if not air or self.stuck:
            return
        if self.cmd:
            self.pos = min(1.0, self.pos + dt / self.t_ext)
        else:
            self.pos = max(0.0, self.pos - dt / self.t_ret)

    @property
    def ext(self) -> bool:
        return self.pos >= 0.98

    @property
    def ret(self) -> bool:
        return self.pos <= 0.02


class Plant:
    def __init__(self, cfg: PlantConfig | None = None):
        teach_all()
        self.cfg = cfg or PlantConfig()
        self.rng = np.random.default_rng(self.cfg.seed)
        self.t = 0.0
        self.mes = None                    # set by the cell: device -> MES results
        self.events: list[dict] = []       # for the HMI (last images, curves)
        self.faults: dict[str, bool] = {}  # injected faults
        self.serial_seq = 0
        self.lot = "26343"
        # safety devices
        self.estop1 = self.estop2 = False
        self.door1_open = self.door2_open = False
        self.hand_in_curtain = 0.0
        self.k1k2_closed = False
        self._k1k2_t = 0.0
        self.air = True
        # panel
        self.btn = {"start": 0.0, "stop": 0.0, "reset": 0.0, "tray": 0.0}
        # drawer + tray
        self.drawer = 0.0                  # 0 in, 1 out
        self.tray = self._new_kit()
        self.rework_nest = None
        self.bearing_ready, self.seal_ready = True, True
        self._fdr_refill = {"bearing": 0.0, "seal": 0.0}
        # dial
        self.dial_angle = 0.0              # deg, multiple of 60 when in position
        self.dial_target = 0.0
        self.nests: dict[int, proc.Part | None] = {n: None for n in range(1, 7)}
        self.pin = Cyl("pin", 0.2, 0.2, pos=0.0)     # pos 1 = retracted
        self.dial_fault = False
        # robot
        self.robot = Robot()
        self._rob_start_last = False
        self.robot_ready_delay = 0.0
        # devices
        self.dmc = {"busy": 0.0, "done": False, "ok": False, "code": ""}
        self.vis = {"busy": 0.0, "done": False, "pass": False, "code": 0, "last": None}
        self.cov_x, self.cov_z = Cyl("covX", 0.45, 0.45), Cyl("covZ", 0.3, 0.3)
        self.cover_held = False
        self.cover_mag = 40
        self.nr = {"busy": False, "t": 0.0, "done": False, "ok": False, "mask": 0, "plan": [], "i": 0}
        self.eol_clamp, self.eol_plug = Cyl("eolClamp", 0.3, 0.3), Cyl("eolPlug", 0.3, 0.3)
        self.eol = {"busy": False, "t": 0.0, "done": False, "pass": False, "code": 0, "res": None}
        self.unl_z, self.unl_x = Cyl("unlZ", 0.3, 0.3), Cyl("unlX", 0.5, 0.5)
        self.div = Cyl("div", 0.25, 0.25)
        self.unl_grip = False
        self.unl_part: proc.Part | None = None
        self.good_out: list[proc.Part] = []
        self.reject_lane: list[proc.Part] = []
        self.scrap: list[proc.Part] = []
        self.eye = {"good": 0.0, "rej": 0.0}
        self._down_t = 0.0
        self.shipped = 0
        # operator
        self.op_pos = np.array(BENCH, float)
        self.op_task = "idle"
        self.op_path: list[tuple[float, float]] = []
        self.op_timer = 0.0
        self.op_carry: list[proc.Part] = []      # reworked parts waiting for the rework nest
        self.op_rework: proc.Part | None = None
        self.op_manual: str | None = None
        self.outputs: dict = {}
        self.scanner = {"d": 9.9, "warn": False, "prot": False, "sp": 0.0, "warn_r": 0.0}

    # ================================================================ kits
    def _new_kit(self) -> dict:
        r = self.cfg.rates
        housings, orient, motors = [], [], []
        for _ in range(6):
            housings.append(True)
            orient.append(self.rng.random() >= r.housing_misoriented)
            motors.append(self.rng.random() >= 0.005)
        return {"housing": housings, "orient": orient, "motor": motors}

    def _new_part(self) -> proc.Part:
        self.serial_seq += 1
        p = proc.make_part(f"RJA{self.lot}-{self.serial_seq:05d}", self.rng, self.cfg.rates)
        forced = [k for k in list(self.faults) if k.startswith("next_") and self.faults[k]]
        for k in forced:
            self.faults[k] = False
            if k == "next_seal_inverted":
                p.seal_state = "inverted"
            elif k == "next_magnet":
                p.cogging_frac = 0.05
            elif k == "next_backlash":
                p.backlash_arcmin = 20.0
            elif k == "next_cross_thread":
                p.thread_defects[3] = "cross"
            elif k == "next_bearing_loose":
                p.bearing_interference_um = 4.0
            elif k == "next_seal_overpress":
                p.seal_overpress = True
        return p

    # ================================================================ faults
    def inject(self, name: str, value: bool = True) -> None:
        self.faults[name] = bool(value)
        stuck = {"dial_pin_stuck": self.pin, "cover_lift_stuck": self.cov_z, "unload_z_stuck": self.unl_z}
        if name in stuck:
            stuck[name].stuck = bool(value)
        if name == "robot_sls_ignore":
            self.robot.ignore_sls = bool(value)
        if name == "air_low":
            self.air = not value
        if name == "cover_mag_empty":
            self.cover_mag = 0 if value else 40

    def consume_fault(self, name: str) -> bool:
        if self.faults.get(name):
            self.faults[name] = False
            return True
        return False

    def f(self, name: str) -> bool:
        return bool(self.faults.get(name))

    # ================================================================ geometry
    def dial_index_count(self) -> int:
        return int(round(self.dial_angle / 60.0)) % 6

    def nest_at(self, pos: int) -> int:
        return ((pos - 1 - self.dial_index_count()) % 6) + 1

    def part_at(self, pos: int) -> proc.Part | None:
        return self.nests[self.nest_at(pos)]

    def set_part_at(self, pos: int, part) -> None:
        self.nests[self.nest_at(pos)] = part

    @property
    def dial_in_pos(self) -> bool:
        a = self.dial_angle % 60.0
        return min(a, 60.0 - a) < 0.3

    @property
    def power(self) -> bool:
        return self.k1k2_closed

    @property
    def air_on(self) -> bool:
        return self.air and self.k1k2_closed

    def log(self, kind: str, serial: str, data: dict) -> None:
        ev = {"t": round(self.t, 2), "kind": kind, "serial": serial, "data": data}
        self.events.append(ev)
        if len(self.events) > 200:
            del self.events[:100]
        if self.mes is not None:
            self.mes.device_result(kind, serial, data, self.t)

    # ================================================================ robot callbacks
    def robot_pick(self, what: str, param: int) -> bool:
        r = self.robot
        if what == "housing":
            if self.drawer > 0.01 or not self.tray["housing"][param - 1]:
                return False
            self.tray["housing"][param - 1] = False
            r.holding = self._new_part()
        elif what == "rework":
            if self.drawer > 0.01 or self.rework_nest is None:
                return False
            r.holding, self.rework_nest = self.rework_nest, None
        elif what == "motor":
            if self.drawer > 0.01 or not self.tray["motor"][param - 1]:
                return False
            self.tray["motor"][param - 1] = False
            r.holding = "motor"
        elif what in ("bearing", "seal"):
            ready = self.bearing_ready if what == "bearing" else self.seal_ready
            if not ready:
                return False
            if what == "bearing":
                self.bearing_ready = False
            else:
                self.seal_ready = False
            self._fdr_refill[what] = 1.2
            r.holding = what
        return True

    def robot_process(self, action: str) -> tuple[int, float]:
        part = self.part_at(2)
        if part is None:
            return 51, 0.2
        if action == "insert":
            code, dur, data = proc.insertion(part, self.rng)
            self.log("insert", part.serial, {"code": code, **data})
            return code, dur
        kind = "bearing" if action == "press_bearing" else "seal"
        code, data = proc.press_curve(kind, part, self.rng)
        self.log(f"press_{kind}", part.serial, {"code": code, **data})
        return code, 1.4 if kind == "bearing" else 0.9

    def robot_release(self, action: str) -> None:
        r = self.robot
        if action == "place_housing" and isinstance(r.holding, proc.Part):
            if self.part_at(1) is None:
                self.set_part_at(1, r.holding)
        r.holding = None

    # ================================================================ I/O
    def read_inputs(self) -> dict:
        r = self.robot
        i: dict = {}
        es1, es2 = not self.estop1, not self.estop2
        i["ES1_Ch1"], i["ES1_Ch2"] = es1, es1 or self.f("es1_ch2_short")
        i["ES2_Ch1"], i["ES2_Ch2"] = es2, es2
        d1, d2 = not self.door1_open, not self.door2_open
        i["DR1_Ch1"], i["DR1_Ch2"] = d1, d1
        i["DR2_Ch1"], i["DR2_Ch2"] = d2, d2
        lc = not self.curtain_broken
        i["LC_OSSD1"], i["LC_OSSD2"] = lc, lc
        sc = self.scanner
        i["SC_Prot1"] = i["SC_Prot2"] = not sc["prot"]
        i["SC_Warn1"] = i["SC_Warn2"] = not sc["warn"]
        i["SC_PersonX_mm"] = int(self.op_pos[0] * 1000)
        i["SC_PersonY_mm"] = int(self.op_pos[1] * 1000)
        i["K1K2_Off"] = not self.k1k2_closed
        i["Rob_StandstillOk"] = r.still_s >= 0.1
        i["Rob_SlsActive"] = r.sls_active
        i["Rob_InInfeedZone"] = r.in_infeed_zone
        i["PB_Start"] = self.btn["start"] > 0
        i["PB_Stop"] = not self.btn["stop"] > 0
        i["PB_Reset"] = self.btn["reset"] > 0
        i["PB_TrayLoaded"] = self.btn["tray"] > 0
        i["Air_Ok"] = self.air
        # infeed
        i["Drw_IsIn"] = self.drawer <= 0.005
        i["Drw_IsOut"] = self.drawer >= 0.995
        i["Drw_TrayPresent"] = True
        i["Tray_HousingPresent"] = sum(1 << k for k in range(6) if self.tray["housing"][k])
        i["Tray_HousingOrientOk"] = sum(1 << k for k in range(6) if self.tray["housing"][k] and self.tray["orient"][k])
        i["Tray_MotorPresent"] = sum(1 << k for k in range(6) if self.tray["motor"][k])
        i["Rwk_NestPresent"] = self.rework_nest is not None
        i["Fdr_BearingReady"] = self.bearing_ready
        i["Fdr_SealReady"] = self.seal_ready and not self.f("seal_feeder_empty")
        # dial
        i["Dial_InPos"] = self.dial_in_pos
        i["Dial_PinIn"] = self.pin.ret
        i["Dial_PinOut"] = self.pin.ext
        i["Dial_DriveFault"] = self.dial_fault
        occ = 0
        if self.dial_in_pos:
            for p in range(1, 7):
                if self.part_at(p) is not None:
                    occ |= 1 << (p - 1)
        i["Dial_NestOcc"] = occ
        # robot
        i["Rob_Ready"] = not r.fault and self.outputs.get("Rob_EStopOk", False) and self.robot_ready_delay <= 0
        i["Rob_Busy"] = r.busy
        i["Rob_Done"] = r.done and self._rob_start_last
        i["Rob_JobEcho"] = r.job
        i["Rob_Result"] = r.result
        i["Rob_InHome"] = r.in_home
        i["Rob_ClearOfDial"] = r.clear_of_dial
        i["Rob_Fault"] = r.fault
        i["Rob_SpeedPct"] = int(round(r.scale * 100 * (0.25 if r.sls_active else 1.0)))
        # P1 DMC
        i["Dmc_Done"] = self.dmc["done"]
        i["Dmc_Ok"] = self.dmc["ok"]
        # P3 vision
        i["Vis_Ready"] = not self.f("camera_offline")
        i["Vis_Done"] = self.vis["done"]
        i["Vis_Pass"] = self.vis["pass"]
        i["Vis_Code"] = self.vis["code"]
        # P4
        i["Cov_XExt"], i["Cov_XRet"] = self.cov_x.ext, self.cov_x.ret
        i["Cov_ZDown"], i["Cov_ZUp"] = self.cov_z.ext, self.cov_z.ret
        i["Cov_VacOk"] = self.cover_held and self.outputs.get("Cov_Vac", False) and not self.f("vacuum_leak")
        i["Cov_MagEmpty"] = self.cover_mag <= 0
        i["Nr_Ready"] = self.power and not self.nr["busy"] and not self.f("nutrunner_offline")
        i["Nr_Busy"] = self.nr["busy"]
        i["Nr_Done"] = self.nr["done"]
        i["Nr_Ok"] = self.nr["ok"]
        i["Nr_ScrewOkMask"] = self.nr["mask"]
        # P5
        i["Eol_Clamped"], i["Eol_Unclamped"] = self.eol_clamp.ext, self.eol_clamp.ret
        i["Eol_PlugIn"], i["Eol_PlugOut"] = self.eol_plug.ext, self.eol_plug.ret
        i["Eol_Ready"] = self.power and self.eol_plug.ext and not self.eol["busy"] and not self.f("eol_offline")
        i["Eol_Busy"] = self.eol["busy"]
        i["Eol_Done"] = self.eol["done"]
        i["Eol_Pass"] = self.eol["pass"]
        i["Eol_FailCode"] = self.eol["code"]
        # P6
        i["Unl_ZDown"], i["Unl_ZUp"] = self.unl_z.ext, self.unl_z.ret
        i["Unl_XOut"], i["Unl_XIn"] = self.unl_x.ext, self.unl_x.ret
        i["Unl_HasPart"] = self.unl_part is not None
        i["Div_RejectPos"], i["Div_GoodPos"] = self.div.ext, self.div.ret
        i["Out_GoodFull"] = len(self.good_out) >= 8
        i["Rej_LaneFull"] = len(self.reject_lane) >= 4
        i["Rej_Entry"] = self.eye["rej"] > 0
        i["Out_Entry"] = self.eye["good"] > 0
        assert set(i) == set(INPUTS), set(INPUTS) ^ set(i)
        return i

    def data_inputs(self) -> dict:
        """Non-I/O device data the PLC reads over the fieldbus (DMC string)."""
        return {"Dmc_Code": self.dmc["code"]}

    def write_outputs(self, out: dict) -> None:
        self.outputs = out

    @property
    def curtain_broken(self) -> bool:
        return self.hand_in_curtain > 0 or self.op_task == "loading"

    # ================================================================ step
    def step(self, dt: float) -> None:
        o = self.outputs
        self.t += dt
        for k in self.btn:
            self.btn[k] = max(0.0, self.btn[k] - dt)
        self.hand_in_curtain = max(0.0, self.hand_in_curtain - dt)
        for k in self.eye:
            self.eye[k] = max(0.0, self.eye[k] - dt)

        # safety contactors (with a welded-contact fault)
        want = bool(o.get("K1K2_On"))
        if want != self.k1k2_closed:
            self._k1k2_t += dt
            if self._k1k2_t >= 0.03 and not (self.k1k2_closed and self.f("k1k2_welded")):
                self.k1k2_closed = want
                self._k1k2_t = 0.0
        else:
            self._k1k2_t = 0.0

        self._step_drawer(dt, o)
        for k in ("bearing", "seal"):
            if self._fdr_refill[k] > 0:
                self._fdr_refill[k] -= dt
                if self._fdr_refill[k] <= 0:
                    if k == "bearing":
                        self.bearing_ready = True
                    else:
                        self.seal_ready = True
        self._step_dial(dt, o)
        self._step_robot(dt, o)
        self._step_dmc(dt, o)
        self._step_vision(dt, o)
        self._step_p4(dt, o)
        self._step_eol(dt, o)
        self._step_unload(dt, o)
        self._step_operator(dt)
        self._step_scanner()

    def _step_drawer(self, dt, o):
        if not o.get("Drw_StoOff"):
            return
        speed = dt / 3.0
        if o.get("Drw_MoveOut") and not o.get("Drw_MoveIn"):
            self.drawer = min(1.0, self.drawer + speed)
        elif o.get("Drw_MoveIn") and not o.get("Drw_MoveOut"):
            self.drawer = max(0.0, self.drawer - speed)

    def _step_dial(self, dt, o):
        self.pin.cmd = bool(o.get("Dial_PinRetract"))
        self.pin.step(dt, self.air_on)
        moving = self.dial_angle != self.dial_target
        if o.get("Dial_Index") and self.power and not moving and self.dial_in_pos:
            if not self.pin.ext:
                self.dial_fault = True       # drive torque limit against the lock pin
            else:
                self.dial_target = round(self.dial_angle / 60.0) * 60.0 + 60.0
                self._dial_start = self.dial_angle
        if not self.dial_in_pos and self.dial_angle == self.dial_target and o.get("Dial_Index") and self.power:
            # a move cut off by a stop: the drive finishes it to the next detent when commanded again
            self.dial_target = (int(self.dial_angle // 60.0) + 1) * 60.0
            self._dial_start = self.dial_angle
        if self.dial_angle != self.dial_target and self.power and not o.get("Dial_Index"):
            # the index drive moves only while the PLC commands it: power coming back
            # after a stop does not finish an interrupted move by itself
            self.dial_target = self.dial_angle
        if self.dial_angle != self.dial_target and self.power:
            if not self.pin.ext and self.pin.pos < 0.5 and not self.dial_in_pos:
                self.dial_fault = True
                self.dial_target = self.dial_angle
                return
            step = 60.0 / 1.1 * dt
            # smooth-ish: slow near the ends
            rem = self.dial_target - self.dial_angle
            done = self.dial_angle - getattr(self, "_dial_start", self.dial_angle)
            k = min(1.0, 0.25 + min(rem, done) / 12.0)
            self.dial_angle = min(self.dial_target, self.dial_angle + step * k * 1.4)

    def _step_robot(self, dt, o):
        r = self.robot
        start = bool(o.get("Rob_Start"))
        if start and not self._rob_start_last and not r.busy and not r.fault:
            r.start(int(o.get("Rob_JobNo", 0)), int(o.get("Rob_Param", 0)))
        if not start:
            r.done = False
        self._rob_start_last = start
        if o.get("Rob_FaultReset"):
            r.fault = False
        estop_ok = bool(o.get("Rob_EStopOk"))
        if not estop_ok:
            self.robot_ready_delay = 0.5    # motors on again after the reset
        elif self.robot_ready_delay > 0:
            self.robot_ready_delay -= dt
        r.step(dt, estop_ok and self.robot_ready_delay <= 0, bool(o.get("Rob_ProtStopOk")),
               bool(o.get("Rob_SlsReq")), self)

    def _step_dmc(self, dt, o):
        d = self.dmc
        if o.get("Dmc_Trigger") and not d["done"]:
            d["busy"] += dt
            if d["busy"] >= 0.25:
                part = self.part_at(1)
                d["ok"] = part is not None and part.dmc_readable and not self.consume_fault("dmc_noread")
                d["code"] = part.serial if d["ok"] else ""
                d["done"] = True
        elif not o.get("Dmc_Trigger"):
            d["busy"], d["done"] = 0.0, False

    def _step_vision(self, dt, o):
        v = self.vis
        if o.get("Vis_Trigger") and not v["done"] and not self.f("camera_offline"):
            v["busy"] += dt
            if v["busy"] >= 0.6:
                part = self.part_at(3)
                if part is None:
                    code, res, img = 31, {"error": "no part"}, None
                else:
                    img = proc.render_image(part, self.rng)
                    code, res = proc.inspect(img)
                v.update(done=True, code=code, last=img)
                v["pass"] = code == 0
                if part is not None:
                    self.log("vision", part.serial, {"code": code, **res})
        elif not o.get("Vis_Trigger"):
            v["busy"], v["done"] = 0.0, False

    def _step_p4(self, dt, o):
        self.cov_x.cmd, self.cov_z.cmd = bool(o.get("Cov_X")), bool(o.get("Cov_Z"))
        self.cov_x.step(dt, self.air_on)
        self.cov_z.step(dt, self.air_on)
        vac = bool(o.get("Cov_Vac")) and self.air
        if vac and not self.cover_held and self.cov_z.ext and self.cov_x.ret and self.cover_mag > 0:
            self.cover_held = True
            self.cover_mag -= 1
        if self.cover_held and not vac:
            self.cover_held = False
            part = self.part_at(4)
            if self.cov_z.ext and self.cov_x.ext and part is not None and self.dial_in_pos:
                part.has_cover = True
        if self.cover_held and self.f("vacuum_leak") and self.cov_z.pos < 0.5:
            self.cover_held = False          # cover falls off on the way
        # screwdriving system
        n = self.nr
        start = bool(o.get("Nr_Start"))
        if start and not n["busy"] and not n["done"] and self.power and not self.f("nutrunner_offline"):
            n.update(busy=True, t=0.0, plan=list(STAR), i=0, mask=0, ok=False, results=[])
        if not start and n["done"]:
            n["done"] = False
        if n["busy"]:
            if not self.power:
                return                       # spindle stops without power, resumes after
            n["t"] += dt
            if n["t"] >= 1.55:
                n["t"] = 0.0
                hole = n["plan"][n["i"]]
                part = self.part_at(4)
                if part is None or not part.has_cover:
                    ok, data = False, {"hole": hole, "ok": False, "reason": "no cover / no part",
                                       "torque_nm": 0.0, "angle_deg": 0.0, "rundown_deg": 0.0, "curve": []}
                else:
                    ok, data = proc.tighten(part, hole, self.rng)
                    if not ok and data["reason"].startswith("no screw"):
                        ok, data = proc.tighten(part, hole, self.rng, refeed=True)   # automatic refeed
                        data["refeed"] = True
                    part.screws_ok[hole - 1] = ok
                if ok:
                    n["mask"] |= 1 << (hole - 1)
                n["results"].append(data)
                n["i"] += 1
                if n["i"] >= 6:
                    n["busy"], n["done"] = False, True
                    n["ok"] = n["mask"] == 0x3F
                    if part is not None:
                        self.log("screws", part.serial, {"ok": n["ok"], "screws": n["results"]})

    def _step_eol(self, dt, o):
        self.eol_clamp.cmd, self.eol_plug.cmd = bool(o.get("Eol_Clamp")), bool(o.get("Eol_Plug"))
        self.eol_clamp.step(dt, self.air_on)
        self.eol_plug.step(dt, self.air_on)
        e = self.eol
        start = bool(o.get("Eol_Start"))
        if start and not e["busy"] and not e["done"] and self.power and self.eol_plug.ext:
            part = self.part_at(5)
            e.update(busy=True, t=0.0, part=part)
            e["res"] = proc.eol_test(part, self.rng) if part is not None else None
        if not start and e["done"]:
            e["done"] = False
        if e["busy"] and self.power and not self.f("eol_offline"):
            e["t"] += dt
            if e["t"] >= 12.0:
                e["busy"], e["done"] = False, True
                res = e["res"]
                if res is None:
                    e["pass"], e["code"] = False, 61
                else:
                    e["pass"], e["code"] = res.code == 0, res.code
                    self.log("eol", e["part"].serial, {"code": res.code, **res.values, "trace": res.trace})

    def _step_unload(self, dt, o):
        self.unl_z.cmd, self.unl_x.cmd = bool(o.get("Unl_Z")), bool(o.get("Unl_X"))
        self.div.cmd = bool(o.get("Div_Reject"))
        for c in (self.unl_z, self.unl_x, self.div):
            c.step(dt, self.air_on)
        grip = bool(o.get("Unl_Grip")) and self.air
        if grip and not self.unl_grip and self.unl_z.ext and self.unl_x.ret and self.dial_in_pos:
            self.unl_part = self.part_at(6)
            if self.unl_part is not None:
                self.set_part_at(6, None)
        if not grip and self.unl_grip and self.unl_part is not None:
            part, self.unl_part = self.unl_part, None
            if self.unl_x.ext:
                if self.div.ext:
                    self.reject_lane.append(part)
                    self.eye["rej"] = 0.25
                elif self.div.ret:
                    self.good_out.append(part)
                    self.eye["good"] = 0.25
                else:
                    self.scrap.append(part)       # dropped between chutes
            elif self.unl_x.ret and self.unl_z.ext and self.part_at(6) is None:
                self.set_part_at(6, part)
            else:
                self.scrap.append(part)
        self.unl_grip = grip
        # downstream takes good parts at its own takt
        if o.get("Out_Conv") and self.good_out:
            self._down_t += dt
            if self._down_t >= self.cfg.downstream_takt_s and not self.f("downstream_stopped"):
                self._down_t = 0.0
                self.good_out.pop(0)
                self.shipped += 1

    # ================================================================ operator
    def _walk_to(self, *pts) -> None:
        self.op_path = [tuple(p) for p in pts]

    def _step_operator(self, dt: float) -> None:
        if self.op_path:
            tgt = np.array(self.op_path[0])
            d = tgt - self.op_pos
            dist = float(np.linalg.norm(d))
            step = 1.2 * dt
            if dist <= step:
                self.op_pos = tgt
                self.op_path.pop(0)
            else:
                self.op_pos = self.op_pos + d / dist * step
            return
        self.op_timer = max(0.0, self.op_timer - dt)
        task = self.op_task
        if task == "walk_in":
            if self.op_timer <= 0:
                self.op_task = "idle"
                self._walk_to(BENCH)
            return
        if task == "loading":
            if self.op_timer <= 0:
                self.tray = self._new_kit()
                if self.op_carry and self.rework_nest is None:
                    self.rework_nest = self.op_carry.pop(0)
                self.op_task = "press_loaded"
                self._walk_to((DRAWER_LOAD[0], DRAWER_LOAD[1] + 0.15))
            return
        if task == "press_loaded":
            self.btn["tray"] = 0.3
            self.op_task = "idle"
            self._walk_to(BENCH)
            return
        if task == "to_lane":
            if self.reject_lane:
                self.op_rework = self.reject_lane.pop(0)
                self.op_task = "reworking"
                self.op_timer = self.cfg.rework_time_s
                self._walk_to(BENCH)
            else:
                self.op_task = "idle"
            return
        if task == "reworking":
            if self.op_timer <= 0:
                self._finish_rework()
                self.op_task = "idle"
            return
        if task == "goto_mag":
            self.op_task = "refill"
            self.op_timer = 5.0
            return
        if task == "refill":
            if self.op_timer <= 0:
                self.cover_mag = 40
                self.op_task = "idle"
                self._walk_to(BENCH)
            return
        if task == "goto_drawer":
            self.op_task = "loading"
            self.op_timer = 4.0
            return
        # idle: decide what to do next
        if self.op_manual == "walk_in":
            self.op_manual = None
            self.op_task = "walk_in"
            self.op_timer = 6.0
            self._walk_to(WALK_IN)
            return
        if not self.cfg.auto_operator:
            return
        if self.drawer >= 0.995 and self.outputs.get("Stack_Blue"):
            self.op_task = "goto_drawer"
            self._walk_to(DRAWER_LOAD)
        elif self.cover_mag <= 4 and not self.f("cover_mag_empty"):
            self.op_task = "goto_mag"
            self._walk_to(COVER_MAG)
        elif self.reject_lane and len(self.op_carry) < 2:
            self.op_task = "to_lane"
            self._walk_to(REJECT_END)

    def _finish_rework(self) -> None:
        part, self.op_rework = self.op_rework, None
        if part is None:
            return
        fail = self.mes.last_failure(part.serial) if self.mes else None
        code = fail[1] if fail else 0
        success = self.rng.random() < self.cfg.rework_success and part.reworked < 2 and code < 100
        if success:
            action = repair(part, code, self.rng)
            part.reworked += 1
            self.op_carry.append(part)
        else:
            action = "scrapped"
            self.scrap.append(part)
        if self.mes:
            self.mes.rework(part.serial, code, action, success, self.t)

    def _step_scanner(self) -> None:
        """Speed and separation monitoring (after ISO/TS 15066):
        S_p = v_h (T_r + T_s) + v_r T_r + C, with v_h = 1.6 m/s, T_r = 0.1 s,
        stopping time T_s growing with robot speed, C = 0.2 m. The protective
        field is sized for the robot's present speed limit (field switching),
        the warning field for full speed + 0.4 m."""
        r = self.robot

        def sp(v):
            return 1.6 * (0.1 + 0.05 + 0.25 * v) + v * 0.1 + 0.2
        pts = [r.tcp[:2], r.elbow[:2]]
        d = min(float(np.linalg.norm(self.op_pos - p)) for p in pts)
        v_lim = 0.25 if r.sls_active else 1.5
        prot_r = sp(v_lim)
        warn_r = sp(1.5) + 0.4
        self.scanner = {"d": round(d, 3), "prot": d < prot_r, "warn": d < warn_r,
                        "sp": round(prot_r, 3), "warn_r": round(warn_r, 3)}

    # ================================================================ snapshot for the HMI
    def scene(self) -> dict:
        r = self.robot

        def pinfo(p):
            if p is None:
                return None
            return {"serial": p.serial, "stage": p.stage}
        nests = {n: pinfo(self.nests[n]) for n in range(1, 7)}
        return {
            "t": round(self.t, 2),
            "dial_angle": round(self.dial_angle, 2),
            "nests": nests,
            "robot": {"tcp": [round(float(x), 3) for x in r.tcp], "elbow": [round(float(x), 3) for x in r.elbow],
                      "q": [round(float(x), 3) for x in r.q], "busy": r.busy, "job": r.job,
                      "speed": round(r.tcp_speed, 3), "scale": round(r.scale, 2), "sls": r.sls_active,
                      "holding": (r.holding if isinstance(r.holding, str) else ("part" if r.holding else None))},
            "drawer": round(self.drawer, 3),
            "tray": self.tray, "rework_nest": pinfo(self.rework_nest),
            "operator": {"pos": [round(float(x), 3) for x in self.op_pos], "task": self.op_task,
                         "carry": len(self.op_carry), "reworking": pinfo(self.op_rework)},
            "scanner": self.scanner, "curtain_broken": self.curtain_broken,
            "estop1": self.estop1, "estop2": self.estop2, "door1": self.door1_open, "door2": self.door2_open,
            "k1k2": self.k1k2_closed, "air": self.air,
            "cyl": {c.name: round(c.pos, 2) for c in (self.pin, self.cov_x, self.cov_z, self.eol_clamp,
                                                         self.eol_plug, self.unl_z, self.unl_x, self.div)},
            "cover_held": self.cover_held, "cover_mag": self.cover_mag,
            "unl_part": pinfo(self.unl_part),
            "good_out": len(self.good_out), "reject_lane": [pinfo(p) for p in self.reject_lane],
            "scrap": len(self.scrap), "shipped": self.shipped,
            "nr": {"busy": self.nr["busy"], "i": self.nr["i"], "mask": self.nr["mask"]},
            "eol": {"busy": self.eol["busy"], "t": round(self.eol["t"], 1)},
            "faults": sorted(k for k, v in self.faults.items() if v),
        }

    # panel helpers
    def press(self, name: str, hold: float = 0.3) -> None:
        self.btn[name] = hold


def repair(part: proc.Part, code: int, rng) -> str:
    """Bench rework: fix the cause of the NOK, return what was done."""
    if code in (11, 12):
        part.insert_burr = False
        part.has_motor = True
        return "deburred housing, motor unit re-seated by hand"
    if code in (21, 22, 23, 26, 27, 31, 32, 33, 34):
        part.bearing_interference_um = 15.0
        part.bearing_shift = (0.0, 0.0)
        part.bearing_pos = (part.bore_offset[0], part.bore_offset[1])
        part.bearing_depth = 6.0
        part.seal_state = "ok"
        part.seal_overpress = False
        part.seal_present = "ok"
        part.seal_pos = part.bearing_pos
        part.seal_depth = 3.0
        return "bearing and seal pressed out and replaced on the bench press"
    if 71 <= code <= 76:
        part.thread_defects.clear()
        part.has_cover = False
        part.screws_ok = [False] * 6
        return "cover removed, thread repaired with insert"
    if code == 61:
        part.seal_overpress = False
        return "seal replaced (friction)"
    if code in (62, 63, 64, 65):
        part.cogging_frac = 0.005
        part.backlash_arcmin = 6.0
        part.imbalance_pct = 1.0
        return "motor-gear unit replaced"
    return "inspected, no action"
