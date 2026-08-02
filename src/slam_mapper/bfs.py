# 0 = free space, 1 = wall
grid = [
    [0, 0, 0, 0, 0],
    [0, 1, 1, 0, 0],
    [0, 0, 1, 0, 0],
    [0, 0, 1, 1, 0],
    [0, 0, 0, 0, 0],
]

start = (0, 0)   # (row, col)  -> top-left
goal  = (4, 4)   # (row, col)  -> bottom-right

# quick helpers
ROWS = len(grid)
COLS = len(grid[0])

def show(grid):
    for row in grid:
        print(" ".join(str(c) for c in row))

show(grid)

from collections import deque

def bfs(grid, start, goal):
    queue = deque([start])        # cells waiting to be explored (the ripple's edge)
    came_from = {start: None}     # for each cell, which cell we reached it FROM

    while queue:
        current = queue.popleft()     # take the oldest waiting cell

        if current == goal:
            break                     # flood touched the goal -> stop

        r, c = current
        neighbors = [(r-1, c), (r+1, c), (r, c-1), (r, c+1)]  # up, down, left, right

        for n in neighbors:
            nr, nc = n
            if nr < 0 or nc < 0 or nr >= ROWS or nc >= COLS:
                continue                      # off the grid
            if grid[nr][nc] == 1:
                continue                      # it's a wall
            if n in came_from:
                continue                      # already flooded, skip

            came_from[n] = current            # record how we got here
            queue.append(n)                   # add to the ripple's edge

    return came_from

came_from = bfs(grid, start, goal)
print(came_from)

def trace_path(came_from, start, goal):
    if goal not in came_from:
        return None                 # flood never reached the goal -> no path

    path = []
    current = goal
    while current is not None:       # walk breadcrumbs back to start
        path.append(current)
        current = came_from[current]

    path.reverse()                   # we built it goal->start, flip it
    return path

path = trace_path(came_from, start, goal)
print("Path:", path)

def show_path(grid, path):
    for r in range(ROWS):
        line = ""
        for c in range(COLS):
            if path and (r, c) in path:
                line += "* "        # the path
            elif grid[r][c] == 1:
                line += "# "        # wall
            else:
                line += ". "        # free
        print(line)

show_path(grid, path)