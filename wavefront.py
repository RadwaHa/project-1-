"""
Building the wavefront value map using BFS with 8-point connectivity.
    1 = obstacle (stays 1 in the value map)
    0 = free space (becomes distance-to-goal + 2 after propagation)
    2 = goal cell (stays 2, it is where the wave starts)
A free cell that the wave can never reach stays 0.
"""


class Queue:
    """FIFO queue implemented with a list and a head index.

    We never call list.pop(0) because it is O(n). Moving `head` forward
    makes dequeue O(1).
    """

    def __init__(self):
        self.items = []
        self.head = 0

    def enqueue(self, item):
        self.items.append(item)

    def dequeue(self):
        item = self.items[self.head]
        self.head += 1
        return item

    def is_empty(self):
        return self.head >= len(self.items)


# 8 neighbours as (row_offset, col_offset)
NEIGHBOR_OFFSETS = [
    (-1, 0), (0, 1), (1, 0), (0, -1),      # up, right, down, left
    (-1, 1), (1, 1), (1, -1), (-1, -1),    # diagonals
]


def find_goal(grid):
    """Return (row, col) of the first cell equal to 2, or None if missing."""
    for r in range(len(grid)):
        for c in range(len(grid[0])):
            if grid[r][c] == 2:
                return (r, c)
    return None


def build_value_map(grid):
    """Propagate the wavefront from the goal (BFS, 8-connectivity).

    grid: 2D list of lists (rows x cols) with 0/1/2 values.
    returns: new 2D list (value_map). The input grid is not modified.
    """
    rows = len(grid)
    cols = len(grid[0])

    # Copy the grid manually 
    value_map = []
    for r in range(rows):
        row = []
        for c in range(cols):
            row.append(grid[r][c])
        value_map.append(row)

    goal = find_goal(value_map)
    if goal is None:
        return value_map          # no goal -> nothing to propagate

    queue = Queue()
    queue.enqueue(goal)           # goal already holds the value 2

    while not queue.is_empty():
        r, c = queue.dequeue()
        next_value = value_map[r][c] + 1
        for dr, dc in NEIGHBOR_OFFSETS:
            nr = r + dr
            nc = c + dc
            if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                continue          # outside the map
            if value_map[nr][nc] == 0:   # free AND not visited yet
                value_map[nr][nc] = next_value
                queue.enqueue((nr, nc))
    return value_map
