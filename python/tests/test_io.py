"""The I/O list is the single source of the PLC process image and the plant."""

import subprocess
import sys
from pathlib import Path

from plant.io_map import INPUTS, IO, OUTPUTS, addresses
from plant.model import Plant

HERE = Path(__file__).resolve().parents[1]


def test_generated_files_are_up_to_date():
    r = subprocess.run([sys.executable, "-m", "tools.gen_io", "--check"], cwd=HERE, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout


def test_names_unique_and_addresses_unique():
    names = [r[0] for r in IO]
    assert len(names) == len(set(names))
    addr = addresses()
    assert len(set(addr.values())) == len(addr)


def test_plant_produces_exactly_the_inputs():
    p = Plant()
    assert set(p.read_inputs()) == set(INPUTS)


def test_every_output_is_written_by_the_program(cell):
    src = "".join(f.read_text() for f in (HERE.parent / "plc" / "st").glob("*.st") if f.name != "GVL_IO.st")
    missing = [o for o in OUTPUTS if f"{o} :=" not in src]
    assert not missing, missing
