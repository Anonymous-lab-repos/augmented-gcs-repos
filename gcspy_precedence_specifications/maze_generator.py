import time
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from collections import deque

def first_row(num_cols: int) -> np.ndarray:
    """Create the first row on the maze.

    Each cell with odd indices is assigned a random ID (>= 2). Cells with 
    different IDs are merged with a 50% probability. Merged cells contain the 
    same ID. Before being merged walls will always be on even indices and have
    an ID of 1.

    Args:
        num_cols:
            The number of walkable columns in the maze.

    Returns:
        A row of length `2*num_cols + 1` which contains  the cell IDs of the 
        merged cells and walls.
    """
    width = 2*num_cols + 1
    row = np.ones(width, dtype=int)

    # Assigns unique IDs to each cell at odd indices
    cell_id = 2
    for cell in range(num_cols):
        row[2*cell + 1] = cell_id
        cell_id += 1

    # Randomly knock down interior walls between cells with different IDs
    for wall in range(2, row.size - 2, 2):
        left_cell = row[wall - 1]
        right_cell = row[wall + 1]

        if left_cell != right_cell and np.random.rand() < 0.5:
            row[wall] = 0

            # Assign the same ID to merged cells
            for cell in range(1, row.size, 2):
                if row[cell] == right_cell:
                    row[cell] = left_cell

    return row


def connect_down(prev_row: np.ndarray) -> np.ndarray:
    """Extends cell IDs from previous row knocking down walls.

    For each unique ID in the previous row at least one of the walls in the next 
    row is assigned this ID. The rest of the cells will remain walls.

    Args:
        prev_row:
            A 1D integer ndarray containing the previous row of the maze.

    Returns:
        A row with extended cells and walls from the previous row.
    """
    row = np.ones_like(prev_row)

    # Find unique IDs and randomly extends at least one down
    for set_id in np.unique(prev_row[prev_row >= 2]):
        set_cells = np.where(prev_row == set_id)[0]
        num_down = 1 + np.random.randint(len(set_cells))
        choices = np.random.choice(set_cells, size=num_down)
        row[choices] = set_id

    return row


def merge_row(prev_row: np.ndarray, merge_prob: float = 0.5) -> np.ndarray:
    """Creates a new row for the maze by merging cells.

    Extends the existing IDs from the previous row and assigns new unique IDs to
    the cells in odd indices. Cells with different IDs are merged with a `50%`
    probability. Before being merged walls will always be on even indices and 
    have and ID of `1`.
    
    Args:
        prev_row:
            1D integer ndarray representing the previous row.
        merge_prob:
            The probability to merge cells with different IDs.

    Returns:
        A row with merged cells and walls.
    """
    row = np.ones_like(prev_row)

    # Copies IDs to new row
    for cell_idx in np.where(prev_row != 1)[0]:
        row[cell_idx] = prev_row[cell_idx]

    # Assigns unique IDs to each cell at odd indices
    cell_id = 2
    cell_ids = set(prev_row[prev_row >= 2])

    for cell in range(1, row.size, 2):
        if row[cell] == 1:
            while cell_id in cell_ids:
                cell_id += 1

            row[cell] = cell_id
            cell_ids.add(cell_id)
            cell_id += 1

    # Randomly knock down interior walls between cells with different IDs
    for wall in range(2, row.size - 2, 2):
        left_cell = row[wall - 1]
        right_cell = row[wall + 1]

        if left_cell != right_cell and np.random.rand() < merge_prob:
            row[wall] = 0

            # Assign the same ID to merged cells
            for cell in range(1, row.size, 2):
                if row[cell] == right_cell:
                    row[cell] = left_cell

    return row


def generate_maze(num_rows: int, num_cols: int) -> np.ndarray:
    """Generates a maze using Eller's algorithm.

    Generates a perfect maze where `0` represents walkable cells and a `1` 
    represents a wall. The maze will be a 2D integer ndarray of size 
    `2*num_rows + 1` by `2*num_cols + 1`. Eller's algorithm builds the maze row 
    by row starting form the top. More information about this algorithm can be 
    found at
    https://weblog.jamisbuck.org/2010/12/29/maze-generation-eller-s-algorithm.

    Args:
        num_rows:
            Number of walkable rows in the maze.
        num_cols:
            Number of walkable columns in the maze.

    Returns:
        A maze of size `2*num_rows + 1` by `2*num_cols + 1` representing the 
        maze where a `0` is a walkable cell and a `1` is a wall. 
    """
    # First two rows, wall row and first merged row
    maze = np.ones((2, 2*num_cols + 1), dtype=int)
    maze[1, :] = first_row(num_cols)

    # Even rows will extend down, odd rows will merge cells together
    for row in range(2, 2*num_rows - 1):
        if row % 2 == 0:
            maze = np.vstack((maze, connect_down(maze[-1, :])))
        else:
            maze = np.vstack((maze, merge_row(maze[-1, :])))

    # Merge cells with 100% probability for the last row
    maze = np.vstack((maze, merge_row(maze[-1, :], 1.0)))
    maze = np.vstack((maze, np.ones_like(maze[-1, :])))

    # Converts all cell IDs to 0, walls remain 1
    maze[maze != 1] = 0

    return maze


def breadth_first_search(
    maze: np.ndarray, 
    start: tuple[int, int]
) -> tuple[dict[tuple[int, int], int], dict[tuple[int, int], tuple[int, int]]]:
    """Performs a breadth-first search through the maze from a starting cell.

    Only cardinal movement (north, south, west, east) is considered in the
    distance calculation. Each cell is considered to be unit distance apart.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall. 
        start:
            The starting cell for the breadth-first search. This is an ordered
            pair `(row, column)`.

    Returns:
        Two dictionaries, one that maps each cell `(row, column)` to the 
        distance from the start, the other one maps each cell to its parent 
        cell.
    """
    moves = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    max_row, max_col = maze.shape

    dist = {start: 0}
    prev = {}
    queue = deque([start])

    while queue:
        current = queue.popleft()

        # Checks all four neighbors of every cell
        for move in moves:
            dr = move[0]
            dc = move[1]
            neighbor = (current[0] + dr, current[1] + dc)

            # Skips neighbors that are out of bounds
            if not (0 <= neighbor[0] < max_row and 0 <= neighbor[1] < max_col):
                continue

            # Skips neighbors which are walls
            if maze[neighbor] == 1:
                continue

            # Skips neighbors already visited
            if neighbor in dist:
                continue

            # Assign a distance and parent cell to each valid neighbor
            dist[neighbor] = dist[current] + 1
            prev[neighbor] = current
            queue.append(neighbor)

    return dist, prev


def create_path(
    prev: dict[tuple[int, int], tuple[int, int]],
    start: tuple[int, int],
    target: tuple[int, int]
) -> list[tuple[int, int]]:
    """Builds a path from a start to target location.

    Args:
        prev:
            Contains all the parent cells of each cell.
        start:
            The start cell for the path, `(row, column)`.
        target:
            The target cell for the path, `(row, column)`.

    Returns:
        The list of cells that define the path from the start to the target.
    """
    path = []
    cell = target

    # Builds path from target to start
    while cell != start:
        path.append(cell)
        cell = prev[cell]

    # Reverses path to start to target
    path.append(start)
    path.reverse()

    return path


def start_and_target(maze: np.ndarray) -> tuple[tuple[int, int], tuple[int, int]]:
    """Chooses a start and a target for the maze.

    The start is chosen randomly, `60%` to be corner, `20%` chance to be a 
    random cell, and `20%` chance to be as close to the center as possible. The 
    target is chosen to be the furthest distance from the start, based off a 
    breadth-first search.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        
    Returns:
        The location `(row, column)` of the start and the target.
    """
    prob = np.random.rand()

    # 60% for start to be a corner
    if prob <= 0.6:
        max_row = maze.shape[0] - 2
        max_col = maze.shape[1] - 2

        corners = [(1, 1), (1, max_col), (max_row, 1), (max_row, max_col)]

        start = corners[np.random.randint(len(corners))]
    # 20% for start to be a random cell
    elif prob <= 0.8:
        start_pos = list(zip(*np.where(maze == 0)))

        start_cell = np.random.choice(len(start_pos))
        start = start_pos[start_cell]
    # 20% for start to be as close to the center of the maze as possible
    else:
        rows, cols = maze.shape
        center_row = int((rows-1)/2)
        center_col = int((cols-1)/2)
        
        # Center of maze
        center = (center_row, center_col)
        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        
        # Moves around randomly until a valid cell is found
        while maze[center] == 1:
            move = np.random.choice(len(moves))
            center_row += moves[move][0]
            center_col += moves[move][1]
            center = (center_row, center_col)

        start = center

    # The target is the furthest distance from the start
    dist, _ = breadth_first_search(maze, start)
    target = max(dist, key=dist.get)

    return start, target


def place_door(
    maze: np.ndarray,
    start: tuple[int, int],
    cell_pos: tuple[int, int], 
    door_dist: int,
    door_num: int
) -> tuple[np.ndarray, tuple[int, int], tuple[int, int]]:
    """Places a door (unlockable wall) in the maze.

    A path is created using a breadth-first search between the start and the
    selected cell. Starting a certain distance from the selected cell, the path 
    is scanned until a valid door location can be placed. This valid location 
    must be inside of a straight hallway. The cell next to the door closest to
    the start will become the door cell. If the path between the start and the
    selected cell is too short no door is placed. If the door placed is too 
    close to the start then it is also not placed.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        start:
            The location of the start, `(row, column)`.
        cell_pos:
            The selected cell, `(row, column)`. This cell is either the maze 
            target, the cell next to a door, or a key.
        door_dist:
            The starting location.
        door_num:
            The current door being placed in the batch. This is used to prompt
            why this specific door could not be placed.

    Returns:
        Modified maze with added door and the locations `(row, column)` of the 
        door and the cell next to the door.
    """
    new_door = None
    new_door_cell = None

    # Finds a path between the start and chosen cell
    _, prev = breadth_first_search(maze, cell_pos)
    path = create_path(prev, cell_pos, start)
    path_length = len(path)
    min_dim = min(maze.shape[0], maze.shape[1])
    
    # Does not place a door if the path is too short
    if path_length < int(min_dim*0.25):
        print(f"\tDoor {door_num} could not be placed: Path too short")
        return maze, new_door, new_door_cell
    
    start_idx = max(2, door_dist)

    # Does not place a door if the door is too close to the start
    if start_idx >= path_length - 3:
        print(f"\tDoor {door_num} could not be placed: Too close to start")
        return maze, new_door, new_door_cell

    # Checks if location is in a hallway
    moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    for idx in range(start_idx, path_length - 1):
        new_door = path[idx]
        door_moves = []

        for move in moves:
            dr = move[0]
            dc = move[1]
            neighbor = (new_door[0] + dr, new_door[1] + dc)

            # Checks for open neighbors
            if maze[neighbor] == 0:
                door_moves.append((dr, dc))

        # Only vertical or horizontal hallways are valid
        door_moves = set(door_moves)
        if door_moves == {(-1, 0), (1, 0)} or door_moves == {(0, -1), (0, 1)}:
            break

    # Places door along the path and finds cell closer to start
    new_door = path[idx]
    new_door_cell = path[idx+1]
    maze[new_door] = 1

    return maze, new_door, new_door_cell


def place_keys(
    maze: np.ndarray, 
    start: tuple[int, int],
    door: tuple[int, int],
    batch: list[int],
) -> tuple[list[tuple[int, int]], tuple[int, int]]:
    """Places keys in the maze and finds the closest key to the start.

    A number of keys is placed based on the given batch size. The first key is
    placed in the furthest cell from the start location. The remaining keys, if
    the batch size is larger than `1`, will be placed in the closest dead ends 
    and corners near the first key. The key closest to the start becomes the 
    cell used for placing a door. If the first key cannot be placed it will 
    return an empty key list and no next target.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        start:
            The location of the start, `(row, column)`.
        door:
            The location of the cell next to the door on the side of the start
            location, `(row, column)`.
        batch:
            The desired number of keys to place. Based on the number of doors
            previously placed.
 
    Returns:
        The locations `(row, column)` of the keys and the closet key to the 
        start.
    """
    new_keys = []
    next_target = None
    
    # Finds the distance of all valid cells from the start
    dist_start, _ = breadth_first_search(maze, start)
    candidates = set(dist_start)

    # Removes start and the cell next to the door
    candidates.discard(start)
    candidates.discard(door)

    # Finds all dead ends and corners in valid cell list
    moves = [(-1,0),(1,0),(0,-1),(0,1)]
    dead_ends = []
    corners = []
    for candidate in candidates:
        open_cells = []
        for move in moves:
            dr = move[0]
            dc = move[1]
            neighbor = (candidate[0]+dr, candidate[1]+dc)
            if maze[neighbor] == 0:
                open_cells.append(move)

        open_count = len(open_cells)
        if open_count == 1:
            dead_ends.append(candidate)
        elif open_count == 2:
            open_cells = set(open_cells)
            if open_cells == {(-1,0),(1,0)} or open_cells == {(0,-1), (0,1)}:
                continue
            else:
                corners.append(candidate)

    # Finds the furthest dead end to place the first key
    max_dist = 0

    first_key = None
    for cell in dead_ends:
        if dist_start[cell] > max_dist:
            max_dist = dist_start[cell]
            first_key = cell

    # Removes dead end where first key was placed
    if first_key in dead_ends:
        dead_ends.remove(first_key)

    # Finds the furthest corner to place the first key if not placed
    if first_key is None:
        for cell in corners:
            if dist_start[cell] > max_dist:
                max_dist = dist_start[cell]
                first_key = cell

        # Removes the corner where the first key was placed
        if first_key in corners:
            corners.remove(first_key)

    # If there are no valid key locations, exits the function
    if first_key is None:
        print("\tCould not find a valid key location")
        return new_keys, next_target

    new_keys = [first_key]

    # Finds the distance of all the cells from the first key placed
    dist_key, _ = breadth_first_search(maze, first_key)

    pool = dead_ends + corners

    # Places remaining keys in dead ends and corners near the first key
    if batch - 1 > 0:
        dist_cell = []
        for cell in pool:
            dist = dist_key[cell]
            dist_cell.append((dist, cell))

        dist_cell.sort()
        num_keys = min(batch-1, len(dead_ends))
        for key in range(num_keys):
            new_keys.append(dist_cell[key][1])

    # Finds the closest key to the start and sets it as the next target
    min_dist = float('inf')
    for cell in new_keys:
        dist = dist_start[cell]
        if dist < min_dist:
            min_dist = dist
            next_target = cell

    return new_keys, next_target


def make_batches(max_doors: int, graph: str = None) -> list[int]:
    """Creates batches for door/key pairs.

    Based on the value of `graph` a batch list will be made. This batch list
    will add up to the max number of doors provided. If `graph` is set to 
    `'n'` then the number of batches will be between `~75%` of the max 
    number of doors and the max number of doors. If `graph` is set to `'w'` 
    then the number of batches will be between `1` and `~25%` of the max number 
    of doors. If no value is provided for `graph` then the number of batches 
    will be between `1` and  the max number of doors.

    Args:
        max_doors:
            The maximum possible doors.
        graph:
            This determines the number of batches. The number of batches and the
            size of the batches can be favored using `'n'` or `'w'`.
        
    Returns:
        A list of batches which is an integer composition of the max number of 
        doors of a random size.
    """
    # Determines the number of batches
    if graph is None:
        low = 1
        high = max_doors+1
        num_batches = np.random.randint(low, high)
    elif graph == 'n':
        low = max(1, round(0.75*max_doors))
        high = max_doors+1
        num_batches = np.random.randint(low, high)
    elif graph == 'w':
        low = 1
        high = max(2, round(0.25*max_doors))+1
        num_batches = np.random.randint(low, high)

    # If batch size is one skips calculations
    if num_batches == 1:
        return [int(max_doors)]

    # Finds an integer composition to generate batches
    parts = np.random.choice((range(1, max_doors)), size=num_batches-1,
                             replace=False)
    parts = np.sort(parts)

    batches = []
    prev = 0
    for part in parts:
        batches.append(int(part - prev))
        prev = part

    batches.append(int(max_doors - prev))
    np.random.shuffle(batches)
        
    return batches


def door_key_maze(
    maze: np.ndarray,
    start: tuple[int, int], 
    target: tuple[int, int],
    max_doors: int = None,
    graph_type: str = None
) -> tuple[np.ndarray, list[tuple[int, int]], list[tuple[int, int]]]:
    """Places batches of doors and keys based on the max number of doors.

    Determines a max number of doors if one is not provided. This only serves as
    an upper bound and does not guarantee placing this many doors. A batch list 
    is then created based on the max number of doors. For every batch, this 
    number of doors are placed one after another and then this number of keys 
    are placed all at once. If less doors are placed than expected the batch is 
    reduced. If the number of keys is less than the number of doors, one door
    is removed and same number of keys are placed. This process continues until
    the number of doors and keys are the same. If no more doors or keys can be 
    placed then the remaining batches are skipped.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        start:
            The location of the start, `(row, column)`.
        target:
            The location of the target, `(row, column)`.
        max_doors:
            The max number of doors. Serves as an upper bound.
        graph_type:
            This determines the number of batches. The number of batches and the
            size of the batches can be favored using `'n'` or `'w'`.

    Returns:
        Modified maze with placed doors and the locations `(row, column)` of 
        every door and key.
    """

    doors = []
    keys = []

    # If no max doors is provided one is calculated based on map size
    if max_doors is None:
        max_doors = min(maze.shape[0], maze.shape[1])//2       

    # Generates batches
    batches = make_batches(max_doors, graph_type)

    # The first path is between the start and the target
    current_target = target

    skip_batches = False

    # Places batches of doors and keys
    for batch in batches:
        if skip_batches:
            print("Skipping remaining batches")
            break

        print(f"Batch: {batch}")
        new_doors  = []
        door_cells = []

        # Distance for the new door is based on batch size
        door_dist = max(maze.shape[0], maze.shape[1])//(batch+1)
        
        # Places each door individually between target/door and the start
        for _ in range(batch):
            maze_copy = maze.copy()
            maze_copy, door, door_cell = place_door(maze_copy, start, 
                                                    current_target, 
                                                    door_dist,
                                                    len(new_doors)+1)
            
            # Remaining doors are skipped if one cannot be placed
            if door is None:
                break

            new_doors.append(door)
            door_cells.append(door_cell)
            current_target = door_cell
            maze = maze_copy

        # If no doors are placed remaining batches are skipped
        if not new_doors:
            print("Skipping remaining batches")
            break

        # Reduced batch size if necessary based on actual doors placed
        if len(new_doors) < batch:
            print(f"\tReducing batch size to {len(new_doors)}")
            batch = len(new_doors)
            
        while True:
            # Places keys
            new_keys, next_target = place_keys(maze, start, door_cells[-1], batch)
            
            # Batch is complete when there are the same number of doors as keys
            if len(new_keys) == batch:
                doors.extend(new_doors[:batch])
                keys.extend(new_keys[:batch])
                current_target = next_target
                if len(new_doors) == 1:
                    print(f"\tPlaced {len(new_doors)} door/key")
                else:
                    print(f"\tPlaced {len(new_doors)} doors/keys")
                
                break
            
            # Batch is reduced (if possible) when there are less keys than doors
            if batch > 1:
                print(f"\tNot enough keys placed: Reducing batch to {batch-1}")

            batch -= 1
            if batch == 0:
                door_to_remove = new_doors.pop(batch)
                maze[door_to_remove] = 0
                door_cells.pop(batch)
                skip_batches = True
                break

            # One door is removed since batch was reduced by one
            door_to_remove = new_doors.pop(batch)
            maze[door_to_remove] = 0
            door_cells.pop(batch)

    return maze, doors, keys


def open_maze(
    maze: np.ndarray, 
    door_pos: list[tuple[int, int]],
    rng: np.random.Generator, 
    perc: float = 0.00
) -> np.ndarray:
    """Removes a percentage of candidate walls from the maze.

    Based on specified percentage a number of walls are removed from the maze.
    A candidate wall is a wall that: 
    - Is in the inside of the maze, not the border
    - Is not a door
    - Is not next to a door
    - Has only two open neighbors which are up/down or left/west

    When a wall is removed, the four cells next to it that were candidate walls
    are no longer considered candidate walls.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        door_pos:
            All the locations of each door `(row, column)`.
        rng:
            A random number generator to ensure reproducibility.
        perc:
            The percent of candidate walls to remove.

    Returns:
        Modified maze with walls removed through out the maze.
    """
    max_row = maze.shape[0] - 1
    max_col = maze.shape[1] - 1

    # Returns maze if no walls are to be removed
    if perc == 0.00:
        return maze

    # Creates a list of valid walls to remove
    candidates = set()
    moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    for row in range(1, max_row):
        for col in range(1, max_col):
            cell = (row, col)

            if maze[cell] == 0 or cell in door_pos:
                continue

            # Skips walls next to locks
            door_count = 0
            for move in moves:
                dr = move[0]
                dc = move[1]
                neighbor = (row + dr, col + dc)

                if neighbor in door_pos:
                    door_count += 1
                    break

            if door_count != 0:
                continue

            # Valid walls are walls with two neighbor walls
            dirs = []
            for move in moves:
                dr = move[0]
                dc = move[1]
                neighbor = (row + dr, col + dc)

                if maze[neighbor] == 0:
                    dirs.append(move)

            open_dirs = set(dirs)
            if len(open_dirs) != 2:
                continue

            # Open neighbors must be horizontal or vertical
            if (open_dirs != {(-1, 0), (1, 0)} 
                and open_dirs != {(0, -1), (0, 1)}):
                continue

            candidates.add((row, col))

    # If no valid walls returns original maze
    if candidates is None:
        return maze
    
    num_candidates = len(candidates)

    # Choose a number of walls to remove (rounded down)
    num_walls = int(min(num_candidates, np.ceil(perc * num_candidates)))

    # Selected number of walls are removed
    candidates = list(candidates)
    rng.shuffle(candidates)
    open_walls = []
    num_walls_opened = 0
    invalid = set()
    for candidate in candidates:

        # Does not include walls next to previously selected walls
        if candidate in invalid:
            continue

        row = candidate[0]
        col = candidate[1]

        if len(open_walls) >= num_walls:
            break

        open_walls.append((row, col))
        candidates.remove(candidate)
        num_walls_opened += 1

        # Removes neighbors around the open wall from being chosen
        for move in moves:
            dr = move[0]
            dc = move[1]
            neighbor = (row + dr, col + dc)
            if neighbor in candidates:
                invalid.add(neighbor)

    print(f"Number of walls opened: {num_walls_opened}")
    wall_rows, wall_cols = zip(*open_walls)
    maze[list(wall_rows), list(wall_cols)] = 0

    return maze


def infeasible_maze(
    maze: np.ndarray, 
    start: tuple[int, int], 
    target: tuple[int, int], 
    rng: np.random.Generator
) -> np.ndarray:
    """Places one random wall which may make the map infeasible.

    Finds all cells inside of hallways. One cell out of all of these cells is
    chosen at random. This cell becomes a new wall. This has the chance to 
    make the maze infeasible, but does not guarantee it. 
    
    Note that the placement of the wall will vary if the maze has had walls 
    removed to open the maze.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        start:
            The location of the start, `(row, column)`.
        target:
            The location of the target, `(row, column)`.
        rng:
            A random number generator to ensure reproducibility.

    Returns:
        Modified maze with one placed in the maze.
    """

    # Finds all valid cells
    moves = [(-1,0),(1,0),(0,-1),(0,1)]
    candidates = set(zip(*np.where(maze == 0)))
    candidates.discard(start)
    candidates.discard(target)

    # Filters only cells in hallways
    hallways = []
    for candidate in candidates:
        row = candidate[0]
        col = candidate[1]
        dirs = []

        for move in moves:
            dr = move[0]
            dc = move[1]
            neighbor = (row+dr,col+dc)
            if maze[neighbor] == 0:
                dirs.append(move)

        dirs = set(dirs)

        if dirs in ({(-1,0), (1,0)}, {(0,-1), (0,1)}):
            hallways.append(candidate)

    # Places wall to block path
    cell = rng.choice(len(hallways))
    blocked = hallways[cell]
    maze[blocked] = 1

    return maze


def merge_partition(
    maze: np.ndarray,
    start: tuple[int, int],
    target: tuple[int, int],
    doors: list[tuple[int, int]],
    keys: list[tuple[int, int]]
) -> tuple[list[list[tuple[int, int]]], list[list[tuple[int, int]]]]:
    """Creates a simple partition of free-space cells and walls.

    The walkable cells and walls are each merged together to reduce the total 
    number of cells. Beginning from the first row and column each cell is 
    checked from top to bottom and left to right. First the cell to the right is 
    checked, if it is the same type it will continue to merge the cells to the
    right until a different type is encountered. If the cell to the right is not
    the same type the cell below is checked. It will continue to merge the
    cells below until a different type is encountered. If there are no cells to 
    the right or below then they they are left as single partition. The start,
    target, doors, and keys are all excluded from any partition.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        start:
            The location of the start, `(row, column)`.
        target:
            The location of the target, `(row, column)`.
        doors:
            All the locations of each door `(row, column)`.
        keys:
            All the locations of each key `(row, column)`.

    Returns:
        A list of partitions and obstacles which each list the cells that belong
        to that partition/obstacle.
        
    """
    rows = maze.shape[0]
    cols = maze.shape[1]

    partitions = []
    obstacles = []
    
    # Sets to check which cells to check 
    seen = set()
    exclude = {start, target} | set(doors) | set(keys)

    for row in range(rows):
        for col in range(cols):
                cell = (row, col)

                # Skips start, target, doors, keys and seen cells
                if cell in seen or cell in exclude:
                    continue

                # Partitions all walkable cells
                if maze[cell] == 0:
                    # Marks cell as seen
                    seen.add(cell)
                    partition = [cell]
                    # Check right cell if it exists
                    while True:
                        if cell[1] < cols - 1:
                            right = (cell[0], cell[1] + 1)

                            # Skips walls, start, target, keys, and cells seen
                            if (maze[right] != 0 or 
                                right in seen or
                                right in exclude):
                                break

                            partition.append(right)
                            seen.add(right)
                            cell = right
                        else:
                            break
                    
                    # Skips bottom check if right was successful
                    if len(partition) == 1:
                        # Checks bottom cell if it exists
                        while True:
                            if cell[0] < rows - 1:
                                down = (cell[0]+ 1, cell[1])

                                # Skips walls, start, target, keys, and cells seen
                                if (maze[down] != 0 or 
                                    down in seen or
                                    down in exclude):
                                    break

                                partition.append(down)
                                seen.add(down)
                                cell = down
                            else:
                                break

                    # Adds partition to list of partitions
                    partitions.append(partition)

                # Partitions all walls
                else:
                    # Marks cell as seen
                    seen.add(cell)
                    obstacle = [cell]
                    # Check right cell if it exists
                    while True:
                        if cell[1] < cols - 1:
                            right = (cell[0], cell[1] + 1)

                            # Skips open cells, doors, and walls seen 
                            if (maze[right] != 1 or 
                                right in seen or
                                right in exclude):
                                break

                            obstacle.append(right)
                            seen.add(right)
                            cell = right
                        else:
                            break

                    # Skips bottom check if right was successful
                    if len(obstacle) == 1:
                        # Checks bottom cell if it exists
                        while True:
                            if cell[0] < rows - 1:
                                down = (cell[0]+ 1, cell[1])

                                # Skips open cells, doors, and walls seen 
                                if (maze[down] != 1 or 
                                    down in seen or
                                    down in exclude):
                                    break

                                obstacle.append(down)
                                seen.add(down)
                                cell = down
                            else:
                                break

                    # Adds partition to list of partitions
                    obstacles.append(obstacle)
    
    return partitions, obstacles


def center(
    cell: tuple[int, int], 
    X: np.ndarray, 
    Y: np.ndarray
) -> tuple[float, float]:
    """Finds the center of a cell.

    Args:
        cell:
            The location of the cell, `(row, column)`.
        X:
            A 2D ndarray containing the x-coordinates of every cell corner.
        Y:
            A 2D ndarray containing the y-coordinates of every cell corner.

    Returns:
        The location `(x, y)` of the cell center.
    """
    row = cell[0]
    col = cell[1]

    x_coords = []
    y_coords = []
    moves = [(0,0), (1,0), (0,1), (1,1)]
    for move in moves:
        dr = move[0]
        dc = move[1]
        x_coords.append(X[row+dr, col+dc])
        y_coords.append(Y[row+dr, col+dc])

    center = (sum(x_coords)/4, sum(y_coords)/4)

    return center


def cell_corners(
    cell: tuple[int, int],
    X: np.ndarray,
    Y: np.ndarray
) -> tuple[list[float], list[float]]:
    """ Finds the x and y-coordinates of the corners of a cell.

    Args:
        cell:
            The location of the cell, `(row, column)`.
        X:
            A 2D ndarray containing the x-coordinates of every cell corner.
        Y:
            A 2D ndarray containing the y-coordinates of every cell corner.

    Returns:
        The `(xs, ys)` of a the corners of a cell.
    """
    x_coords = [
        X[cell[0][0], cell[0][1]],
        X[cell[0][0], cell[0][1]+1],
        X[cell[0][0]+1, cell[0][1]+1],
        X[cell[0][0]+1, cell[0][1]],
    ]

    y_coords = [
        Y[cell[0][0], cell[0][1]],
        Y[cell[0][0], cell[0][1]+1],
        Y[cell[0][0]+1, cell[0][1]+1],
        Y[cell[0][0]+1, cell[0][1]],
    ]

    return x_coords, y_coords


def segment_corners(
    segment: list[tuple[int, int]],
    X: np.ndarray,
    Y: np.ndarray
) -> tuple[list[float], list[float]]:
    """Calculates the corners of a list of cells that form a segment.

    Args:
        segment:
            The list of cells that make up a given segment.
        X:
            A 2D ndarray containing the x-coordinates of every cell corner.
        Y:
            A 2D ndarray containing the y-coordinates of every cell corner.

    Returns:
        The `(xs, ys)` of a the corners of a cell.
    """
    
    rows = []
    cols = []

    # If segment only contains one cell min/max row and column will be the same
    if len(segment) == 1:
        min_row = segment[0][0]
        max_row = segment[0][0]
        min_col = segment[0][1]
        max_col = segment[0][1]

    # Find all rows and columns in the segment
    else:
        for cell in segment:
            rows.append(cell[0])
            cols.append(cell[1])

        # Finds the min/max row/column
        min_row = min(rows)
        max_row = max(rows)
        min_col = min(cols)
        max_col = max(cols)

    # Corners from the mesh grid of max/min row/column
    x0 = X[min_row, min_col]
    x1 = X[min_row, max_col + 1]
    x2 = X[max_row + 1, max_col + 1]
    x3 = X[max_row + 1, min_col]

    y0 = Y[min_row, min_col]
    y1 = Y[min_row, max_col + 1]
    y2 = Y[max_row + 1, max_col + 1]
    y3 = Y[max_row + 1, min_col]

    # Finds min and max values of each corner
    x_min = min(x0, x1, x2, x3)
    x_max = max(x0, x1, x2, x3)
    y_min = min(y0, y1, y2, y3)
    y_max = max(y0, y1, y2, y3)

    # Polygon order lower-left, lower-right, upper-right, upper-left
    x_coords = [x_min, x_max, x_max, x_min]
    y_coords = [y_min, y_min, y_max, y_max]

    return x_coords, y_coords


def computer_corners(
    maze: np.ndarray, 
    rng: np.random.Generator,
    cell_type: str = 's',
    width: float = 1.0, 
    height: float = 1.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Computes the coordinates of each cell corner in the maze.

    Both x and y coordinates are normalized in `[0,1]` and then the 
    x-coordinates are scaled by `width` and the y-coordinates are scaled by
    `height`. There are three different types of cell types:
    - `'s'`: Each cell is a grid of squares all the same size.
    - `'r'`: The columns/rows get random widths/heights.
        - These widths/heights will sum to `1` before being scaled.
    - `'j'`: Each cell has every corner perturbed slightly.
        - Each has a unique shape.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        rng:
            A random number generator to ensure reproducibility.
        cell_type:
            Defines the shape of each cell.
        width:
            Total width to scale x-coordinates to.
        height:
            Total height to scale y-coordinates to.

    Returns:
        Two 2D arrays containing the locations `(x, y)` of every cell corner.
    """
    rows = maze.shape[0]
    cols = maze.shape[1]

    # Will make each cell a perfect squares
    if cell_type == 's' or cell_type == 'j':
        # Uniform grid
        x_edges = np.linspace(0, 1, cols + 1)
        y_edges = np.linspace(0, 1, rows + 1)

    # Will make each cell a different sized rectangles
    elif cell_type=='r':
        # Each cell is given a random weight
        col_weights = rng.uniform(0.5, 1.5, size=cols)
        row_weights = rng.uniform(0.5, 1.5, size=rows)

        # Width and height for each cell is assigned
        col_widths = col_weights / col_weights.sum()
        row_heights = row_weights / row_weights.sum()

        # A meshgrid is built for the maze
        x_edges = np.concatenate(([0], np.cumsum(col_widths)))
        y_edges = np.concatenate(([0], np.cumsum(row_heights)))


    X, Y = np.meshgrid(x_edges, y_edges)

    # Will make each cell a different sized rectangle
    if cell_type=='j':
        # Each cell corner is shift up/down and left/right slightly
        dx = 1.0/rows
        dy = 1.0/cols
        for i in range(1, rows):
            for j in range(1, cols):
                X[i, j] += rng.uniform(-0.25*dx, 0.25*dx)
                Y[i, j] += rng.uniform(-0.25*dy, 0.25*dy)

    # Scales total width/height
    X *= width
    Y *= height

    return X, Y


def edge_list(
    maze: np.ndarray, 
    start: tuple[int, int], 
    target: tuple[int, int], 
    doors: list[tuple[int, int]], 
    keys: list[tuple[int, int]],
    labels: np.ndarray, 
    cell_type: str = 's'
) -> tuple[
    dict[str, list[tuple[int, int]]], 
    list[str, str],
    list[list[tuple[int, int]]],
    list[list[tuple[int, int]]]
    ]:
    """Creates a list of edges between cells.

    The cells will first be merged, if possible (cell type not `'j'`). 
    These cells will become the nodes for the graph. For each node the neighbors
    will be check to see if they are valid nodes. If they are valid nodes then 
    they will become an edge. Nodes will have the following labels:
    - `'S'` for the start.
    - `'G'` for the target.
    - `'D#'` for a door, where `#` represents the door number.
    - `'K#'` for a key, where `#` represents the key number.
    - `'C#'` for a cell, where `#` represents the cell number.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        start:
            The location of the start, `(row, column)`.
        target:
            The location of the target, `(row, column)`.
        doors:
            All the locations of each door `(row, column)`.
        keys:
            All the locations of each key `(row, column)`.
        labels:
            The randomized order of the door/key pairs.
        cell_type:
            Defines the shape of each cell.

    Returns:
        Each node with the cells `(row, column)` that belong to that node, the 
        edge lists between each node pair, and the list of walls as a list of
        cells `(row, column)`.
        

    """
    # Only merges cells if the cell type is 's' or 'r'
    if cell_type != 'j':
        partitions, obstacles = merge_partition(maze, start, target, doors, keys)
    else:
        partitions = []
        obstacles = []
        exclude = {start, target} | set(doors) | set(keys)

        rows = maze.shape[0]
        cols = maze.shape[1]
        for row in range(rows):
            for col in range(cols):
                cell = (row, col)
                if cell in exclude:
                    continue

                if maze[cell] == 0:
                    partitions.append([cell])
                else:
                    obstacles.append([cell])

    # Creates nodes for start, target, doors, keys, and walkable cells
    nodes_cells = {"s": [start]}
    nodes_cells["t"] = [target]

    for idx, door in enumerate(doors):
        nodes_cells[f"d{labels[idx]}"] = [door]

    for idx, key in enumerate(keys):
        nodes_cells[f"k{labels[idx]}"] = [key]

    for idx, partition in enumerate(partitions):
        if isinstance(partition, tuple):
            nodes_cells[f"c{idx + 1}"] = [partition]
        else:
            nodes_cells[f"c{idx + 1}"] = partition

    # Constructs the edges by check each cell in the maze and its neighbors
    edges = []
    moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]

    door_set = set(doors)
    key_set = set(keys)
    seen = set()

    # Partition map for each cell, quicker look-up
    partition_map = np.zeros((maze.shape[0], maze.shape[1]), dtype=int)
    for id, partition in enumerate(partitions, start=1):
        for cell in partition:
            partition_map[cell] = id

    for node, cells in nodes_cells.items():
        for cell in cells:
            # Avoids duplicate edges
            seen.add(cell)

            # Finds the partition
            cell_partition = partition_map[cell]
            for move in moves:
                dr = move[0]
                dc = move[1]
                neighbor = (cell[0]+dr, cell[1]+dc)

                # Skips cells already checked
                if neighbor in seen:
                    continue
                    
                # Skips neighbors that are walls
                if maze[neighbor] == 1 and neighbor not in door_set:
                    continue
 
                # Adds edge if neighbor is the start, target, door, or key
                if neighbor == start:
                    edge = (node, "s")
                    edges.append(edge)
                    continue
                elif neighbor == target:
                    edge = (node, "t")
                    edges.append(edge)
                    continue
                elif neighbor in door_set:
                    for idx, door in enumerate(doors):
                        if neighbor == door:
                            door = f"d{labels[idx]}"
                            edge = (node, door)
                            edges.append(edge)
                    continue
                elif neighbor in key_set:
                    for idx, key in enumerate(keys):
                        if neighbor == key:
                            key = f"k{labels[idx]}"
                            edge = (node, key)
                            edges.append(edge)
                    continue
                
                # Checks each partition, if the cell is not in the same 
                # partition as the neighbor it becomes an edge
                neighbor_partition = partition_map[neighbor]
                if (neighbor_partition != 0 and 
                    neighbor_partition != cell_partition):
                    edges.append((node, f"c{neighbor_partition}"))

    print(f"\nNumber of nodes: {len(nodes_cells)}")
    print(f"Number of edges: {len(edges)}")

    return nodes_cells, edges, obstacles


def vertex_representation(
    X: np.ndarray,
    Y: np.ndarray,
    node_cells: dict[str, list[list[tuple[int, int]]]],
    obstacles: list[list[tuple[int, int]]],
    cell_type: str = 's'
) -> tuple[
    tuple[list[float], list[float]],
    tuple[list[float], list[float]],
    list[tuple[list[float], list[float]]],
    list[tuple[list[float], list[float]]],
    list[tuple[list[float], list[float]]],
    list[tuple[list[float], list[float]]]
]:
    """Calculates the coordinate locations of all nodes.

    Calculates the x and y-coordinates of each node. This will also provide the 
    x and y-coordinates of each obstacle. Obstacles are not included in the node
    list.

    Args:
        X:
            A 2D ndarray containing the x-coordinates of every cell corner.
        Y:
            A 2D ndarray containing the y-coordinates of every cell corner.
        node_cells:
            A dictionary with the node as `'s'`, `'t'`, `'d#'`, `'k#'`, or 
            `'c#'` and the list of cells that belong to that node.
        obstacles:
            A list of obstacles with which cells belong to that obstacle.
        cell_type:
            Defines the shape of each cell.
    
    Returns:
        Each node with a label and the `(xs, ys)` that make up that node. The 
        obstacles are provided in a list without labels.
    """
    nodes = {}
    walls = []
    if cell_type != 'j':
        for node, cells in node_cells.items():
            coords = segment_corners(cells, X, Y)
            nodes[node] = coords

        for obstacle in obstacles:
            coords = segment_corners(obstacle, X, Y)
            walls.append(coords)
    else:
        for node, cell in node_cells.items():
            coords = cell_corners(cell, X, Y)
            nodes[node] = coords

        for obstacle in obstacles:
            coords = cell_corners(obstacle, X, Y)
            walls.append(coords)
    
    return nodes, walls


def plot_maze(
    maze: np.ndarray,
    X: np.ndarray,
    Y: np.ndarray,
    nodes: dict[str, tuple[list[float], list[float]]],
    walls: list[tuple[list[float], list[float]]],
) -> None:
    """Plots the maze with start, target, doors, keys, and the partitioned cells.

    The plot does not invert the y-axis. This means `(0,0)` is located in the
    bottom left and thus the rows are numbered bottom to top not top to bottom. 

    Plots each node as polygons. Light blue cells are walkable cells. Dark gray 
    cells are walls. The blue square with the `s` is the start. The green square
    with the `t` is the target. Doors are red squares with a given number (`D_#`). 
    Keys are yellow squares with a give number (`K_#`), that matches to the 
    respective door.

    Args:
        maze:
            2D integer ndarray where `0` represents a walkable cell and `1` 
            represents a wall.
        X:
            A 2D ndarray containing the x-coordinates of every cell corner.
        Y:
            A 2D ndarray containing the y-coordinates of every cell corner.
        nodes:
            The `(xs, ys)` of each node.
        walls:
            A list of the `(xs, ys)` of each obstacle.

    Returns:
        A matplotlib figure plotting the maze with the start, target, doors, keys,
        walkable cells, and walls.
    """
    _, ax = plt.subplots()
    # Changes font
    plt.rcParams['font.family'] = 'cm'
    plt.rcParams['font.family'] = 'serif'

    # If the maze is a square it will force the plot to be square
    if maze.shape[0] == maze.shape[1]:
        ax.set_aspect('equal')

    ax.set_xlim(np.min(X), np.max(X))
    ax.set_ylim(np.min(Y), np.max(Y))
    ax.axis('off')
    
    # Plots labels and polygons for all nodes
    for node, coords in nodes.items():
        node_type = node[0]
        value = node[1:]
        x = coords[0]
        y = coords[1]
        if node_type == 's':
            ax.fill(x, y, color='#b8daf7', edgecolor='k')
            ax.text(sum(x)/4, sum(y)/4, 's', color='#014c63', 
                     ha='center', va='center')
        elif node_type == 't':
            ax.fill(x, y, color='#c7dab6', edgecolor='k')
            ax.text(sum(x)/4, sum(y)/4, 't', color='#3b5828', 
                     ha='center', va='center')
        elif node_type == 'd':
            ax.fill(x, y, color='#ff9292', edgecolor='k')
            ax.text(sum(x)/4, sum(y)/4, rf"$\mathcal{{D}}_{{{value}}}$", 
                    color='#890000', ha='center', va='center')
        elif node_type == 'k':
            ax.fill(x, y, color='#f4e59a', edgecolor='k')
            ax.text(sum(x)/4, sum(y)/4, rf"$\mathcal{{K}}_{{{value}}}$",
                    color="#8b7000", ha='center', va='center')
        elif node_type == 'c':
            ax.fill(x, y, color='#ebf3fb', edgecolor='k')
            
    # Walls are dark gray cells
    for wall in walls:
        x_coords = wall[0]
        y_coords = wall[1]
        ax.fill(x_coords, y_coords, color='#484848', edgecolor='k')

    plt.draw()


def plot_graph(
    nodes: dict[str, tuple[list[float], list[float]]], 
    edges: list[str, str], 
    X: np.ndarray, 
    Y: np.ndarray, 
) -> None:
    """Plots a graph of the nodes in the maze.

    Plots the edges connecting each of the nodes in the graph. The nodes are 
    color coded in the same was as the plot. The start node is blue with an `s`,
    the target node is green with a `t`, doors nodes are red labeled as `D_#`, 
    keys nodes are yellow `K_#`, and walkable nodes are light blue.

    Args:
        nodes:
            The x and y-coordinates of each node.
        edges:
            The node pairs that make up each edge.
        X:
            A 2D ndarray containing the x-coordinates of every cell corner.
        Y:
            A 2D ndarray containing the y-coordinates of every cell corner.

    Returns:
        A matplotlib plot which plots the start, target, doors, keys, and all
        walkable cells and which of these are connected to each other.

    """
    _, ax = plt.subplots()
    ax.set_aspect('equal')
    ax.axis('off')

    # Calculates the center location of each node
    centers = {}
    for node, coords in nodes.items():
        x = coords[0]
        y = coords[1]
        centers[node] = (sum(x)/4, sum(y)/4)

    # Plots each edge
    for edge in edges:
        node_1 = edge[0]
        node_2 = edge[1]
        coords_1 = centers[node_1]
        coords_2 = centers[node_2]
        x_coords = [coords_1[0], coords_2[0]]
        y_coords = [coords_1[1], coords_2[1]]
        ax.plot(x_coords, y_coords, color='k', linewidth=1, zorder=1) 

    # Calculates a radius for the node based on cell sizes
    cell_width = np.mean(np.diff(X[0, :]))
    cell_height = np.mean(np.diff(Y[:, 0]))
    base_size = min(cell_width, cell_height)
    radius = 0.4 * base_size

    # Plots each node as a color coded circle with a label
    for node, center in centers.items():
        node_type = node[0]
        x = center[0]
        y = center[1]
        if len(node) > 1:
            value = node[1:]
        if node_type == 's':
            cell = Circle((x, y), radius=radius, facecolor='#b8daf7', 
                          edgecolor='k', zorder=3)
            ax.add_patch(cell)
            ax.text(x, y, 's', color='#014c63',
                    ha='center', va='center')
        elif node_type == 't':
            cell = Circle((x, y), radius=radius, facecolor='#c7dab6', 
                          edgecolor='k', zorder=3)
            ax.add_patch(cell)
            ax.text(x, y, 't', color="#1b1b1b",
                     ha='center', va='center')
        elif node_type == 'd':
            cell = Circle((x, y), radius=radius, facecolor='#ff9292', 
                          edgecolor='k', zorder=3)
            ax.add_patch(cell)
            ax.text(x, y, rf"$\mathcal{{D}}_{{{value}}}$", color='#890000', 
                    ha='center', va='center')
        elif node_type == 'k':
            cell = Circle((x, y), radius=radius, facecolor='#f4e59a', 
                          edgecolor='k', zorder=3)
            ax.add_patch(cell)
            ax.text(x, y, rf"$\mathcal{{K}}_{{{value}}}$", color="#8b7000", 
                    ha='center', va='center')
        elif node_type == 'c':
            cell = Circle((x, y), radius=radius, facecolor='#ebf3fb', 
                          edgecolor='k', zorder=3)
            ax.add_patch(cell)


def generate_map(
    num_rows: int, 
    num_cols: int, 
    seed: int = None, 
    max_doors: int = None,
    graph_type: str = None,
    open_walls: float = 0.00,
    cell_type: str = 's',
    width: float = 1.0, 
    height: float = 1.0,
    plot: bool = True, 
    infeasible: bool = False
) -> tuple[
    np.ndarray,
    tuple[int, int],
    tuple[int, int],
    list[tuple[int, int]],
    list[tuple[int, int]],
    np.ndarray,
    np.ndarray
]:
    """Generates a perfect maze with keys and doors.

    A perfect maze is generated using Eller's algorithm. A start location is 
    randomly chosen and the target is chosen as the furthest cell from the start.
    Doors and keys are placed in batches ensuring that there are always the
    same number of keys as doors for every batch. There is an option to open up
    the maze and/or make the maze infeasible, if desired. The maze can also be 
    plotted to visually see the layout of the maze. The graph of the maze will
    also be plotted. Both plots are optional.
    
    Args:
        num_rows:
            Number of walkable rows in the maze.
        num_cols:
            Number of walkable columns in the maze.
        max_doors:
            The max number of doors. Serves as an upper bound.
        graph_type:
            This determines the number of batches. The number of batches and the
            size of the batches can be favored using `'n'` or `'w'`.
        open_walls:
            The percent of candidate walls to remove.
        cell_type:
            Defines the shape of each cell.
        width:
            Total width to scale x-coordinates to.
        height:
            Total height to scale y-coordinates to.
        plot:
            Determines whether to plot the maze or not. By default this is
            set to True.
        block:
            Determines if there is a chance to make the maze infeasible. By 
            default this is set to False.

    Returns:
        A maze as a 2D integer ndarray with walkable cells and walls, the
        locations (row, column) of the start, target, doors, and keys, and the
        locations `(x, y)` of every cell corner.
    """
    # RNG generators
    np.random.seed(seed)
    open_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
    infeasible_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
    cell_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
    label_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
    open_rng = np.random.default_rng(open_rng_seed)
    infeasible_rng = np.random.default_rng(infeasible_rng_seed)
    cell_rng = np.random.default_rng(cell_rng_seed)
    label_rng = np.random.default_rng(label_rng_seed)

    # Generates perfect maze
    maze = generate_maze(num_rows, num_cols)

    # Chooses a start and target
    start, target = start_and_target(maze)

    # Places doors and keys
    maze, doors, keys = door_key_maze(maze, start, target, max_doors, graph_type)
    print(f"\nTotal doors/keys placed: {len(keys)}\n")

    # Knocks down walls in the maze
    if open_walls != 0.0:
        maze = open_maze(maze, doors, open_rng, open_walls)

    # Will block a random path
    if infeasible:
        maze = infeasible_maze(maze, start, target, infeasible_rng)

    # Calculates corner points for all cells
    X, Y = computer_corners(maze, cell_rng, cell_type, width, height)

    # Shuffles order of door/key pairs
    num_doors = len(doors)
    labels = np.arange(1, num_doors + 1)
    label_rng.shuffle(labels)

    # Creates edge list
    node_cells, edges, obstacles = edge_list(maze, start, target, doors, keys, 
                                             labels, cell_type)
    # Creates partitions 
    nodes, walls = vertex_representation(X, Y, node_cells, obstacles, cell_type)

    # Plots map using vertex representation of cells
    if plot:
        plot_maze(maze, X, Y, nodes, walls)
        plot_graph(nodes, edges, X, Y)

    return nodes, edges


if __name__ == "__main__":
    start_time = time.time()
    SEED = np.random.randint(0, 2**32, dtype=np.uint32)
    print("Seed:", SEED)
    generate_map(
        num_rows=10,
        num_cols=10,
        seed=SEED,
        max_doors=None,
        graph_type=None,
        open_walls=0.00,
        cell_type='s',
        width=1.0,
        height=1.0,
        plot=True,
        infeasible=False
    )

    end_time = time.time()

    total_time = end_time - start_time
    print(f"\nTotal time: {total_time}")

    plt.show()
