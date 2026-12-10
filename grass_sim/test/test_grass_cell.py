import pytest

from grass_sim.grass_cell import (
    GrassCell,
    GrassState,
    convert_cell_grid
)


def test_grass_cell_creation():
    cell = GrassCell(
        row=2,
        column=3,
        x=0.35,
        y=0.25,
        z=0.12,
        size=0.1,
        height=0.15
    )

    assert cell.row == 2
    assert cell.column == 3
    assert cell.x == 0.35
    assert cell.y == 0.25
    assert cell.z == 0.12
    assert cell.size == 0.1
    assert cell.height == 0.15


def test_default_grass_state():
    cell = GrassCell(
        row=0,
        column=0,
        x=0.05,
        y=0.05,
        z=0.0,
        size=0.1,
        height=0.15
    )

    assert cell.state == GrassState.UNCUT


def test_grass_state_conversion():
    cell = GrassCell(
        row=0,
        column=0,
        x=0.05,
        y=0.05,
        z=0.0,
        size=0.1,
        height=0.15,
        state=2
    )

    assert cell.state == GrassState.MEDIUM_CUT
    assert isinstance(cell.state, GrassState)


def test_convert_cell_grid():
    cell_grid = [
        [
            {
                'row': 0,
                'column': 0,
                'x': 0.05,
                'y': 0.05,
                'z': 0.1,
                'size': 0.1
            },
            {
                'row': 0,
                'column': 1,
                'x': 0.15,
                'y': 0.05,
                'z': 0.2,
                'size': 0.1
            }
        ]
    ]

    config = {
        'grass': {
            'states': {
                'uncut': 0.15,
                'high_cut': 0.03,
                'medium_cut': 0.02,
                'low_cut': 0.01
            }
        }
    }

    grass_grid = convert_cell_grid(cell_grid, config)

    assert len(grass_grid) == 1
    assert len(grass_grid[0]) == 2

    first_cell = grass_grid[0][0]

    assert isinstance(first_cell, GrassCell)
    assert first_cell.row == 0
    assert first_cell.column == 0
    assert first_cell.z == 0.1
    assert first_cell.height == 0.15
    assert first_cell.state == GrassState.UNCUT

    second_cell = grass_grid[0][1]

    assert isinstance(second_cell, GrassCell)
    assert second_cell.column == 1
    assert second_cell.z == 0.2
