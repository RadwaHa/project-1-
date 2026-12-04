# Wavefront Part 1

**File:** `wavefront.py`

## What it does
Builds the wavefront value map from the map matrix:
- Finds the goal cell (`2`)
- Propagates the wave outward with BFS and 8-point connectivity
- Obstacles stay `1`, the goal stays `2`, reachable free cells get `distance + 2`
- Free cells the wave cannot reach stay `0`

The BFS queue is (`Queue` class).

## Usage
```python
from wavefront import build_value_map

value_map = build_value_map(grid)  # grid: list of lists; returns a new list of lists
```

## Complexity
- Time: O(R*C)
- Space: O(R*C)