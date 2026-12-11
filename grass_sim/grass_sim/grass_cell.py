from enum import IntEnum

class CellState(IntEnum):
    UNCUT = 0
    HIGH_CUT = 1
    MEDIUM_CUT = 2
    LOW_CUT = 3

# Class defining a grass cell
class GrassCell:
    def __init__(
        self,
        row: int,
        column: int,
        x: float,
        y: float,
        z: float,
        size: float,
        height: float,
        state: CellState = CellState.UNCUT,
    ):
        self.row = row
        self.column = column
        self.x = x
        self.y = y
        self.z = z
        self.size = size
        self.height = float(height)
        self.state = CellState(state)

    # Used to set the state and grass height of a cell
    def set_state(self, new_state, config):
        self.state = CellState(new_state)
        state_names = {
            CellState.UNCUT: 'uncut',
            CellState.HIGH_CUT: 'high_cut',
            CellState.MEDIUM_CUT: 'medium_cut',
            CellState.LOW_CUT: 'low_cut'
        }
        self.height = float(config['grass']['states'][state_names[self.state]])

class ChunkState(IntEnum):
    INACTIVE = 0
    ACTIVE = 1

# Class defining a chunk of grass cells
class GrassChunk:
    def __init__(
        self,
        row: int,
        column: int,
        cells: list[GrassCell],
        state: ChunkState = ChunkState.INACTIVE,
    ):
        self.row = row
        self.column = column
        self.cells = cells
        self.state = ChunkState(state)

        #Gazebo Model Information
        self.model_name = f'grass_chunk_{row}_{column}'
        self.spawned = False
        self.spawned_state: ChunkState | None = None
