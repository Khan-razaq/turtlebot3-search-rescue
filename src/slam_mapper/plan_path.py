from collections import deque
import numpy as np
from map_loader import load_map, cell_to_world, world_to_cell


def bfs(grid, start, goal):
    rows, cols = grid.shape
    queue = deque([start])
    came_from = {start: None}

    while queue:
        current = queue.popleft()
        if current == goal:
            break

        r, c = current
        for n in [(r-1, c), (r+1, c), (r, c-1), (r, c+1)]:
            nr, nc = n
            if nr < 0 or nc < 0 or nr >= rows or nc >= cols:
                continue
            if grid[nr][nc] == 1:      # wall / unknown
                continue
            if n in came_from:
                continue
            came_from[n] = current
            queue.append(n)

    # trace back
    if goal not in came_from:
        return None
    path = []
    cur = goal
    while cur is not None:
        path.append(cur)
        cur = came_from[cur]
    path.reverse()
    return path


if __name__ == "__main__":
    grid, resolution, origin = load_map("/home/rak/turtlebot3-search-rescue/src/map.yaml")
    total_rows = grid.shape[0]

    # find all free cells
    free = np.argwhere(grid == 0)      # list of [row, col] that are free
    print("total free cells:", len(free))

    # pick two free cells far apart: small row+col as start, large as goal
    s = free[np.argmin(free[:, 0] + free[:, 1])]
    g = free[np.argmax(free[:, 0] + free[:, 1])]
    start = (int(s[0]), int(s[1]))
    goal  = (int(g[0]), int(g[1]))

    print("start cell:", start, "free?", grid[start[0]][start[1]] == 0)
    print("goal  cell:", goal,  "free?", grid[goal[0]][goal[1]] == 0)

    path = bfs(grid, start, goal)
    if path is None:
        print("NO PATH found")
    else:
        print("path found, length:", len(path), "cells")
        world_path = [cell_to_world(r, c, resolution, origin, total_rows) for (r, c) in path]
        print("start in world (m):", world_path[0])
        print("goal  in world (m):", world_path[-1])