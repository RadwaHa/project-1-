
def extract_trajectory(value_map, start_row, start_col):
    """
    Follow the lowest valued neighbour from the start to the goal
    Neighbour priority (as required)
        up- right, down, left, up-right, down-right, down-left, up-left

    args:
        value_map: 2D list produced by the wavefront algorithm
        start_row: starting row 
        start_col: starting column 

    return:
        a list of row & col tuples from the start to the goal 
        Returns an empty list if the start is invalid on an obstacle enclosed or if no path exists
    """
    rows = len(value_map)
    cols = len(value_map[0])

    # priority order of the 8 neighbours: U, R, D, L, UR, DR, DL, UL
    row_offsets = [-1, 0, 1, 0, -1, 1, 1, -1]
    col_offsets = [0, 1, 0, -1, 1, 1, -1, -1]

    # start must be inside the map
    if start_row < 0 or start_row >= rows or start_col < 0 or start_col >= cols:
        return []

    # start must be a reachable free cell (value >= 2)
    # value 1 = obstacle, 0 = enclosed / not reached by the wavefront
    if value_map[start_row][start_col] < 2:
        return []

    current_row = start_row
    current_col = start_col
    trajectory = [(current_row, current_col)]

    # keep moving until we reach the goal (value 2)
    while value_map[current_row][current_col] > 2:
        best_value = value_map[current_row][current_col]
        best_row = -1
        best_col = -1

        for k in range(8):
            next_row = current_row + row_offsets[k]
            next_col = current_col + col_offsets[k]

            # Stay inside the map
            if next_row < 0 or next_row >= rows or next_col < 0 or next_col >= cols:
                continue

            neighbour_value = value_map[next_row][next_col]

            # ignore obstacles (1) and unreachable cells (0)
            # strict '<' keeps the first (highest priority) neighbour on ties
            if neighbour_value >= 2 and neighbour_value < best_value:
                best_value = neighbour_value
                best_row = next_row
                best_col = next_col

        # no lower neighbour found : stuck (should not happen on a valid map)
        if best_row == -1:
            return []

        current_row = best_row
        current_col = best_col
        trajectory.append((current_row, current_col))

    return trajectory


    """
    Big O:
  Time:  O(L), where L is the path length. Each step checks a fixed
         number (8) of neighbours. In the worst case L <= R * C
         (R = rows, C = columns).
   Space: O(L) to store the trajectory
    """