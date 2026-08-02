import yaml
import numpy as np
from PIL import Image
import os

def load_map(yaml_path):
    with open(yaml_path, "r") as f:
        meta = yaml.safe_load(f)

    resolution = meta["resolution"]          # meters per cell
    origin = meta["origin"]                  # [x, y, theta] of bottom-left corner, in meters
    img_file = meta["image"]                 # the .pgm filename

    # the pgm sits next to the yaml
    img_path = os.path.join(os.path.dirname(yaml_path), img_file)
    img = Image.open(img_path)
    pixels = np.array(img)

    # map_server convention: white(~254)=free, black(0)=wall, gray(205)=unknown
    # we treat anything not clearly free as blocked (unknown = don't drive there)
    grid = np.where(pixels >= 250, 0, 1)     # 0 free, 1 wall

    return grid, resolution, origin


def cell_to_world(row, col, resolution, origin, total_rows):
    x = origin[0] + col * resolution
    y = origin[1] + (total_rows - row) * resolution
    return (x, y)

def world_to_cell(x, y, resolution, origin, total_rows):
    col = int((x - origin[0]) / resolution)
    row = int(total_rows - (y - origin[1]) / resolution)
    return (row, col)

def inflate_grid(grid, resolution, robot_radius_m):
    """Grow every wall outward by robot_radius so a point-path stays body-safe."""
    import numpy as np
    inflate_cells = int(round(robot_radius_m / resolution))
    walls = np.argwhere(grid == 1)
    inflated = grid.copy()
    rows, cols = grid.shape
    for (r, c) in walls:
        r0 = max(0, r - inflate_cells)
        r1 = min(rows, r + inflate_cells + 1)
        c0 = max(0, c - inflate_cells)
        c1 = min(cols, c + inflate_cells + 1)
        inflated[r0:r1, c0:c1] = 1
    return inflated

if __name__ == "__main__":
    yaml_path = "/home/rak/turtlebot3-search-rescue/src/map.yaml"   # change if your file is named/located differently
    grid, resolution, origin = load_map(yaml_path)

    # print("grid shape (rows, cols):", grid.shape)
    # print("resolution (m/cell):", resolution)
    # print("origin (m):", origin)
    # print("free cells:", int((grid == 0).sum()), " wall cells:", int((grid == 1).sum()))
    total_rows = grid.shape[0]

    # pick any cell, round-trip it
    test_cell = (50, 60)
    world = cell_to_world(*test_cell, resolution, origin, total_rows)
    back = world_to_cell(*world, resolution, origin, total_rows)

    print("start cell:", test_cell)
    print("-> world (meters):", world)
    print("-> back to cell:", back)

