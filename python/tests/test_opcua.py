"""The OPC UA path: the HMI side can read tags and write only HMI_* tags."""

import asyncio
import json
import threading

import pytest

asyncua = pytest.importorskip("asyncua")

from cell.runner import CellRunner, serve  # noqa: E402


def test_opcua_read_write_roundtrip():
    runner = CellRunner(speed=20.0, warmup=30.0)
    th = threading.Thread(target=runner.loop, daemon=True)
    th.start()
    srv = threading.Thread(target=lambda: asyncio.run(serve(runner, "127.0.0.1", 48499, period=0.1)), daemon=True)
    srv.start()

    async def client():
        from asyncua import Client, ua
        for _ in range(50):
            try:
                async with Client("opc.tcp://127.0.0.1:48499/cell/") as c:
                    idx = await c.get_namespace_index("urn:actuator-cell-twin:plc")
                    state = c.get_node(f"ns={idx};s=PLC.StateText")
                    cell = await c.nodes.objects.get_child([f"{idx}:Cell"])
                    await asyncio.sleep(0.3)
                    assert await state.read_value() == "EXECUTE"
                    serials = await c.get_node(f"ns={idx};s=PLC.Nest_Serial").read_value()
                    assert len(serials) == 6 and any(serials)
                    r = await cell.call_method(ua.NodeId("WriteTag", idx), "K1K2_On", "false")
                    assert r.startswith("error")
                    r = await cell.call_method(ua.NodeId("WriteTag", idx), "HMI_Cmd_Stop", "true")
                    assert r == "ok"
                    r = await cell.call_method(ua.NodeId("SimCommand", idx), json.dumps({"type": "caption", "text": "hi"}))
                    assert r == "ok"
                    for _ in range(100):
                        await asyncio.sleep(0.2)
                        if await state.read_value() in ("STOPPING", "STOPPED"):
                            return True
                    return False
            except (ConnectionError, OSError):
                await asyncio.sleep(0.2)
        return False

    try:
        assert asyncio.run(client())
        assert runner.caption == "hi"
    finally:
        runner.stop_flag = True
