"""Real-time runtime of the twin with an OPC UA server.

    python -m cell.runner                      # opc.tcp://127.0.0.1:4840, real time
    python -m cell.runner --speed 4 --warmup 120

The soft PLC, the plant model and the MES run in lockstep in a worker thread
(paced to wall-clock time x speed). The asyncio OPC UA server publishes

  Objects/Cell/PLC/<tag>   every PLC global (arrays as OPC UA arrays), 200 ms
  Objects/Cell/Sim/Scene   JSON snapshot of the plant for the 2-D view
  Objects/Cell/Sim/Media   JSON: last vision image (PNG, base64), press curve,
                           screw curves, EOL trace
  Objects/Cell/Sim/Caption text overlay used by the demo recording

and two methods:

  WriteTag(name, json_value)   the HMI's only way into the PLC: HMI_* tags only
  SimCommand(json)             the plant side: buttons, E-stops, doors, the
                               operator, fault injection

This is the same split as a virtual commissioning set-up with a PLC
simulator: the HMI talks to the PLC over OPC UA, the plant talks to the PLC
I/O image.
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import io
import json
import logging
import threading
import time
from pathlib import Path

import numpy as np

from cell.virtual_cell import STATE_NAMES, VirtualCell
from plant.model import PlantConfig

ROOT = Path(__file__).resolve().parents[2]
NS_URI = "urn:actuator-cell-twin:plc"


def png_b64(img: np.ndarray) -> str:
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode()


class CellRunner:
    """Owns the cell, paces it, applies commands under a lock."""

    def __init__(self, speed: float = 1.0, seed: int = 1, db: str | None = None, warmup: float = 0.0):
        self.cell = VirtualCell(PlantConfig(seed=seed), db_path=db or ":memory:")
        self.speed = speed
        self.lock = threading.Lock()
        self.caption = ""
        self.media: dict = {}
        self._media_seen = 0
        self.stop_flag = False
        self.cell.power_up()
        if warmup > 0:
            self.cell.start()
            self.cell.run(warmup)
            self.cell.hmi("HMI_Cmd_CountReset")
            self.cell.run(0.05)
            self._collect_media()

    def loop(self) -> None:
        dt = self.cell.scan_ms / 1000.0
        next_t = time.perf_counter()
        while not self.stop_flag:
            with self.lock:
                self.cell.tick()
                if self.cell._n % 20 == 0:
                    self._collect_media()
            next_t += dt / self.speed
            sleep = next_t - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            elif sleep < -0.5:
                next_t = time.perf_counter()

    def _collect_media(self) -> None:
        p = self.cell.plant
        evs = p.events
        for ev in evs[-40:]:
            k = ev["kind"]
            if k == "vision" and p.vis.get("last") is not None:
                self.media["vision"] = {"serial": ev["serial"], "t": ev["t"], "data": ev["data"],
                                        "png": png_b64(p.vis["last"])}
            elif k in ("press_bearing", "press_seal", "insert", "screws", "eol"):
                self.media[k] = {"serial": ev["serial"], "t": ev["t"], "data": ev["data"]}

    # ---- commands
    def write_tag(self, name: str, value) -> None:
        if not name.startswith("HMI_"):
            raise ValueError("only HMI_* tags are writable")
        with self.lock:
            self.cell.hmi(name, value)

    def sim_command(self, cmd: dict) -> None:
        p = self.cell.plant
        kind = cmd.get("type")
        with self.lock:
            if kind == "button":
                p.press(cmd["name"], float(cmd.get("hold", 0.3)))
            elif kind == "estop":
                setattr(p, f"estop{int(cmd.get('which', 1))}", bool(cmd["value"]))
            elif kind == "door":
                setattr(p, f"door{int(cmd.get('which', 1))}_open", bool(cmd["value"]))
            elif kind == "curtain":
                p.hand_in_curtain = float(cmd.get("seconds", 2.0))
            elif kind == "walk_in":
                p.op_manual = "walk_in"
            elif kind == "inject":
                p.inject(cmd["fault"], bool(cmd.get("value", True)))
            elif kind == "auto_operator":
                p.cfg.auto_operator = bool(cmd["value"])
            elif kind == "mes_online":
                self.cell.mes.online = bool(cmd["value"])
            elif kind == "caption":
                self.caption = str(cmd.get("text", ""))
            elif kind == "speed":
                self.speed = max(0.1, float(cmd["value"]))
            else:
                raise ValueError(f"unknown command {kind!r}")

    def scene(self) -> dict:
        with self.lock:
            s = self.cell.plant.scene()
            s["mes_online"] = self.cell.mes.online
            s["speed"] = self.speed
            s["sim_t"] = round(self.cell.t, 2)
        return s


# ======================================================================= OPC UA
def _variant(value):
    from asyncua import ua
    if isinstance(value, bool):
        return ua.Variant(value, ua.VariantType.Boolean)
    if isinstance(value, int):
        return ua.Variant(value, ua.VariantType.Int32)
    if isinstance(value, float):
        return ua.Variant(value, ua.VariantType.Double)
    if isinstance(value, str):
        return ua.Variant(value, ua.VariantType.String)
    if isinstance(value, list):
        if not value:
            return ua.Variant([], ua.VariantType.Int32)
        return ua.Variant(value, _variant(value[0]).VariantType)
    return ua.Variant(str(value), ua.VariantType.String)


def _plain(v):
    if hasattr(v, "data"):          # STArray
        return [_plain(x) for x in v.data]
    return v


async def serve(runner: CellRunner, host: str, port: int, period: float = 0.2) -> None:
    from asyncua import Server, ua
    from asyncua.common.methods import uamethod

    logging.getLogger("asyncua").setLevel(logging.WARNING)
    server = Server()
    await server.init()
    server.set_endpoint(f"opc.tcp://{host}:{port}/cell/")
    server.set_server_name("Actuator cell twin - soft PLC")
    idx = await server.register_namespace(NS_URI)
    cell_obj = await server.nodes.objects.add_object(idx, "Cell")
    plc_obj = await cell_obj.add_object(idx, "PLC")
    sim_obj = await cell_obj.add_object(idx, "Sim")

    plc = runner.cell.plc
    names = [d.name for d in plc.global_decls if not hasattr(plc.read(d.name), "__dict__")
             or hasattr(plc.read(d.name), "data")]
    nodes = {}
    for n in names:
        v = _plain(plc.read(n))
        node = await plc_obj.add_variable(ua.NodeId(f"PLC.{n}", idx), n, _variant(v))
        nodes[n] = node
    scene_node = await sim_obj.add_variable(ua.NodeId("Sim.Scene", idx), "Scene", "{}")
    media_node = await sim_obj.add_variable(ua.NodeId("Sim.Media", idx), "Media", "{}")
    caption_node = await sim_obj.add_variable(ua.NodeId("Sim.Caption", idx), "Caption", "")

    @uamethod
    def write_tag(parent, name: str, json_value: str) -> str:
        try:
            runner.write_tag(name, json.loads(json_value))
            return "ok"
        except (ValueError, KeyError) as e:
            return f"error: {e}"

    @uamethod
    def sim_command(parent, json_cmd: str) -> str:
        try:
            runner.sim_command(json.loads(json_cmd))
            return "ok"
        except (ValueError, KeyError) as e:
            return f"error: {e}"

    await cell_obj.add_method(ua.NodeId("WriteTag", idx), "WriteTag", write_tag,
                              [ua.VariantType.String, ua.VariantType.String], [ua.VariantType.String])
    await cell_obj.add_method(ua.NodeId("SimCommand", idx), "SimCommand", sim_command,
                              [ua.VariantType.String], [ua.VariantType.String])

    async with server:
        print(f"OPC UA server on opc.tcp://{host}:{port}/cell/  ({len(nodes)} PLC tags)", flush=True)
        last_media = ""
        while not runner.stop_flag:
            with runner.lock:
                snap = {n: _plain(plc.read(n)) for n in names}
            for n, v in snap.items():
                await server.write_attribute_value(nodes[n].nodeid, ua.DataValue(_variant(v)))
            await server.write_attribute_value(scene_node.nodeid, ua.DataValue(ua.Variant(json.dumps(runner.scene()))))
            with runner.lock:
                media = json.dumps(runner.media)
            if media != last_media:
                await server.write_attribute_value(media_node.nodeid, ua.DataValue(ua.Variant(media)))
                last_media = media
            await server.write_attribute_value(caption_node.nodeid, ua.DataValue(ua.Variant(runner.caption)))
            await asyncio.sleep(period)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=4840)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--db", default=str(ROOT / "python" / "data" / "traceability.db"))
    ap.add_argument("--warmup", type=float, default=0.0, help="simulated seconds of production before going real time")
    ap.add_argument("--fresh-db", action="store_true", help="delete the database first")
    args = ap.parse_args()
    if args.fresh_db and Path(args.db).exists():
        Path(args.db).unlink()
    runner = CellRunner(args.speed, args.seed, args.db, args.warmup)
    th = threading.Thread(target=runner.loop, daemon=True)
    th.start()
    print(f"cell running at {args.speed}x, state {STATE_NAMES[runner.cell.plc.read('CellState')]}", flush=True)
    try:
        asyncio.run(serve(runner, args.host, args.port))
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop_flag = True
        with runner.lock:
            runner.cell.mes.commit()


if __name__ == "__main__":
    main()
