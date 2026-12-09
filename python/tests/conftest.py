import pytest

from cell.virtual_cell import VirtualCell
from plant.model import PlantConfig
from plant.process import DefectRates


@pytest.fixture
def cell():
    """A running cell with no random defects, so each test controls its parts."""
    c = VirtualCell(PlantConfig(seed=3, rates=DefectRates().scaled(0.0)))
    c.power_up()
    c.start()
    return c


@pytest.fixture
def warm(cell):
    """The cell after 3 minutes of production: every station has a part."""
    cell.run(180)
    return cell
