"""PLC program + plant model + MES in lockstep: the virtual commissioning bench.

    cell = VirtualCell()
    cell.power_up()                # safety reset, Auto
    cell.start(); cell.run(120)
    cell.tag("GoodCount")

Each tick: plant inputs -> PLC process image, MES handshake, one PLC scan,
PLC outputs -> plant, plant step. Time only advances in tick(), so a test of
10 minutes of production runs in seconds and is exactly repeatable.
"""

from __future__ import annotations

from pathlib import Path

from mes.service import MesService
from plant.io_map import OUTPUTS, TYPES
from plant.model import Plant, PlantConfig
from stplc import SoftPLC

ROOT = Path(__file__).resolve().parents[2]
ST_DIR = ROOT / "plc" / "st"
ST_FILES = ["GVL_IO.st", "GVL_Cell.st", "FB_Safety.st", "FB_Common.st", "FB_Stations.st", "PRG_Main.st"]

STATE_NAMES = {0: "STOPPED", 1: "STARTING", 2: "EXECUTE", 3: "SUSPENDED", 4: "STOPPING", 5: "ABORTED"}


def load_plc() -> SoftPLC:
    return SoftPLC.from_files([ST_DIR / f for f in ST_FILES], program="PRG_Main")


class VirtualCell:
    def __init__(self, cfg: PlantConfig | None = None, scan_ms: int = 10, db_path: str = ":memory:"):
        self.plc = load_plc()
        self.plant = Plant(cfg)
        self.mes = MesService(db_path)
        self.plant.mes = self.mes
        self.scan_ms = scan_ms
        self.plc.write("ScanMs", scan_ms)
        self.t = 0.0
        self._n = 0
        self.hooks: list = []       # callables(cell) run every tick (tests, recorders)

    def tick(self) -> None:
        p, plc = self.plant, self.plc
        for k, v in p.read_inputs().items():
            plc.write(k, bool(v) if TYPES[k] == "BOOL" else int(v))
        for k, v in p.data_inputs().items():
            plc.write(k, v)
        self.mes.poll(plc, self.t)
        plc.scan(self.scan_ms)
        p.write_outputs({k: plc.read(k) for k in OUTPUTS})
        p.step(self.scan_ms / 1000.0)
        self.t += self.scan_ms / 1000.0
        self._n += 1
        if self._n % 10 == 0:
            self.mes.log_alarms(plc.read("Alarm_Code").data, plc.read("Alarm_Active").data, self.t)
            self.mes.log_state(STATE_NAMES.get(plc.read("CellState"), "?"), self.t)
        if self._n % 500 == 0:
            self.mes.commit()
        for h in self.hooks:
            h(self)

    def run(self, seconds: float, until=None) -> bool:
        n = int(round(seconds * 1000 / self.scan_ms))
        for _ in range(n):
            self.tick()
            if until is not None and until():
                return True
        return until is None

    def tag(self, name: str):
        return self.plc.read(name)

    @property
    def state(self) -> str:
        return STATE_NAMES[self.plc.read("CellState")]

    # ---- operator actions
    def press(self, button: str, hold: float = 0.3) -> None:
        self.plant.press(button, hold)
        self.run(hold + 0.05)

    def hmi(self, tag: str, value=True) -> None:
        if not tag.startswith("HMI_"):
            raise ValueError("the HMI may only write HMI_* tags")
        self.plc.write(tag, value)

    def power_up(self) -> None:
        """Safety reset after power-on, fault reset, Auto mode."""
        self.run(1.0)
        self.press("reset")
        self.run(0.5)
        self.hmi("HMI_Cmd_Reset")
        self.run(0.5)

    def start(self) -> None:
        self.hmi("HMI_Cmd_Start")
        self.run(2.5)

    def alarms(self) -> list[int]:
        codes = self.plc.read("Alarm_Code").data
        act = self.plc.read("Alarm_Active").data
        return [c for c, a in zip(codes, act) if a]
