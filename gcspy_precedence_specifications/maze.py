import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from collections import deque


class Maze:
    """Creates a maze with options add elements of interest.

    A perfect maze is created using Eller's algorithm. This elements can be added to the
    maze including a start cell, target cell, doors, and keys. The maze structure can be
    modified by removing a percentage of walls or adding a number of walls. The maze can
    be plotted alongside a graph representation of the maze. There is a simple
    partitioning algorithm that can be toggled which reduces the amount of nodes in the
    graph.

    Attributes:
        seed: The seed used to generate this maze.
        rows: The number of free space rows.
        cols: The number of free space columns.
        height: The total number of rows.
        width: The total number of columns.
        start: The location of the start cell, (row, column).
        start: The location of the target cell, (row, column).
        doors: The location of the door(s), (row, column).
        keys: The location of the key(s), (row, column).
        removed_walls: A flag for when walls have been removed.
        partition: Determines whether or not to partition the maze.
        node_cells: The location of each node, (row, column).
        nodes: The location of each node, (xs, ys) in vertex representation.
        walls: The location of each wall, (xs, ys) in vertex representation.
        edges: Each pair of nodes that are connected.
        maze: The maze representation of the maze.
        cell_type: The shape of each cell in the maze.
        open_rng: Controls the RNG when removing walls.
        infeasible_rng: Controls the RNG when adding walls.
        cell_rng: Controls the RNG for the jittered cells.
        label_rng: Controls the RNG for the door/key labels.
        maze_x_coords: The xs-coordinates of every cell.
        maze_y_coords: The ys-coordinates of every cell.
        batches: The amount of doors/keys to be placed at each step.
        maze_copy: A temporary copy of the maze used when placing doors.
        current_target: A temporary cell which is used to place doors.
        verbose: Displays extra information for door/key placement.
        labels: Stores the label for each door/key.
        removed_walls: The location of walls removed, (row, column).
        walls_added: The location of walls added, (row, column).
        partitions: The set of cells that make up each partition, (row, column).
        obstacles: The set of cells that make up each obstacle, (row, column).
        maze_plot: Stores the current plot of the maze.
        graph_plot: Stores the current plot of the graph.
    """

    def __init__(
        self,
        dim: tuple[int, int],
        seed: int = None,
        cell_type: str = "r",
        partition: bool = True,
    ) -> None:
        """Initializes Maze by creating a perfect maze using the given parameters.

        Args:
            dim: The size of the maze, `(r, c) -> (2*r+1, 2*c+1)`.
            seed: The seed for the maze, used for reproducibility.
            cell_type: The cell typed used when creating the maze.
            partition: Determines if the maze will be partitioned.
        """
        if seed is None:
            self.seed = np.random.randint(0, 2**32, dtype=np.uint32)
        else:
            self.seed = seed
        np.random.seed(self.seed)
        self.rng_generate()
        self.rows, self.cols = dim
        self.height = 2 * self.rows + 1
        self.width = 2 * self.cols + 1

        self.start = None
        self.target = None
        self.doors = []
        self.keys = []
        self.walls = []
        self.edges = []
        self.removed_walls = False
        self.partition = partition
        self.node_cells = {}
        self.nodes = {}

        self.maze = np.ones((2, self.width), dtype=int)
        self.first_row()

        for row in range(2, 2 * self.rows - 1):
            if row % 2 == 0:
                self.maze = np.vstack((self.maze, self.down()))
            else:
                self.maze = np.vstack((self.maze, self.merge()))

        self.maze = np.vstack((self.maze, self.merge(1.0)))
        self.maze = np.vstack((self.maze, np.ones(self.width)))
        self.maze[self.maze != 1] = 0
        self.cell_type = cell_type
        self.compute_corners()

    def rng_generate(self) -> None:
        """Generates RNG generators for each of the RNG processes."""
        open_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
        infeasible_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
        cell_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)
        label_rng_seed = np.random.randint(0, 2**32, dtype=np.uint32)

        self.open_rng = np.random.default_rng(open_rng_seed)
        self.infeasible_rng = np.random.default_rng(infeasible_rng_seed)
        self.cell_rng = np.random.default_rng(cell_rng_seed)
        self.label_rng = np.random.default_rng(label_rng_seed)

    def first_row(self) -> None:
        """Creates the first row of the maze."""
        row = np.ones(self.width, dtype=int)
        cell_id = 2
        for cell in range(self.cols):
            row[2 * cell + 1] = cell_id
            cell_id += 1

        for wall in range(2, row.size - 2, 2):
            left_cell = row[wall - 1]
            right_cell = row[wall + 1]
            if left_cell != right_cell and np.random.rand() < 0.5:
                row[wall] = 0
                for cell in range(1, row.size, 2):
                    if row[cell] == right_cell:
                        row[cell] = left_cell
        self.maze[1, :] = row

    def down(self) -> np.ndarray:
        """Expands the maze downward.

        Returns:
            A row with extended cells and walls from the previous row.
        """
        prev_row = self.maze[-1, :]
        row = np.ones_like(prev_row)
        unique_ids = np.unique(prev_row[prev_row >= 2])

        for set_id in unique_ids:
            set_cells = np.where(prev_row == set_id)[0]
            num_down = 1 + np.random.randint(len(set_cells))
            choices = np.random.choice(set_cells, size=num_down, replace=False)
            row[choices] = set_id

        return row

    def merge(self, merge_prob: float = 0.5) -> np.ndarray:
        """Merges cells with different cell IDs.

        Args:
            merge_prob: The probability cells with different IDs merge.

        Returns:
            A row with merged cells and walls.
        """
        prev_row = self.maze[-1, :]
        row = np.ones_like(prev_row)
        row[np.where(prev_row != 1)] = prev_row[prev_row != 1]

        cell_id = 2
        cell_ids = set(prev_row[prev_row >= 2])
        for cell in range(1, row.size, 2):
            if row[cell] == 1:
                while cell_id in cell_ids:
                    cell_id += 1
                row[cell] = cell_id
                cell_ids.add(cell_id)
                cell_id += 1

        for wall in range(2, row.size - 2, 2):
            left_cell = row[wall - 1]
            right_cell = row[wall + 1]
            if left_cell != right_cell and np.random.rand() < merge_prob:
                row[wall] = 0
                for cell in range(1, row.size, 2):
                    if row[cell] == right_cell:
                        row[cell] = left_cell

        return row

    def compute_corners(self) -> None:
        """Calculates the coordinates of each cell based on the cell type."""
        if self.cell_type in ("s", "j"):
            x_edges = np.linspace(0, 1, self.width + 1)
            y_edges = np.linspace(0, 1, self.height + 1)
        elif self.cell_type == "r":
            x_edges = np.zeros(self.width + 1)
            y_edges = np.zeros(self.height + 1)
            perc = 0.5
            x_cell = 1 / ((1 + perc) * self.cols + perc)
            x_wall = x_cell * perc
            y_cell = 1 / ((1 + perc) * self.rows + perc)
            y_wall = y_cell * perc

            for i in range(self.width):
                x_edges[i + 1] = x_edges[i] + (x_wall if i % 2 == 0 else x_cell)
            for i in range(self.height):
                y_edges[i + 1] = y_edges[i] + (y_wall if i % 2 == 0 else y_cell)

        self.maze_x_coords, self.maze_y_coords = np.meshgrid(x_edges, y_edges)

        if self.cell_type == "j":
            dx = 1.0 / self.width
            dy = 1.0 / self.height
            for i in range(1, self.height):
                for j in range(1, self.width):
                    self.maze_x_coords[i, j] += self.cell_rng.uniform(
                        -0.25 * dx, 0.25 * dx
                    )
                    self.maze_y_coords[i, j] += self.cell_rng.uniform(
                        -0.25 * dy, 0.25 * dy
                    )

    def breadth_first_search(
        self, start: tuple[int, int]
    ) -> tuple[dict[tuple[int, int], int], dict[int, int]]:
        """Breadth-first search that works with maze array format.

        Args:
            start: Starting cell for the search.

        Returns:
            One dictionary with distances and another for parent cells.
        """
        moves = [(1, 0), (0, 1), (-1, 0), (0, -1)]
        dist = {start: 0}
        prev = {}
        queue = deque([start])

        while queue:
            current = queue.popleft()
            for dr, dc in moves:
                neighbor = (current[0] + dr, current[1] + dc)
                row, col = neighbor
                if not (0 <= row < self.height and 0 <= col < self.width):
                    continue
                if self.maze[neighbor] == 1 or neighbor in dist:
                    continue
                dist[neighbor] = dist[current] + 1
                prev[neighbor] = current
                queue.append(neighbor)

        return dist, prev

    def create_path(
        self,
        prev: dict[tuple[int, int], tuple[int, int]],
        start: tuple[int, int],
        target: tuple[int, int],
    ) -> list[tuple[int, int]]:
        """Builds a path from a start to target location.

        Args:
            prev: Contains all parent cells of each cell.
            start: Start cell of the path.
            target: Target cell of the path.

        Returns:
            A list of cells that create a path.
        """
        path = []
        cell = target

        while cell != start:
            path.append(cell)
            cell = prev[cell]
        path.append(start)
        path.reverse()

        return path

    def start_and_target(self, target: bool = True) -> None:
        """Places a start and target cell in the maze.
        
        Args:
            target: Determines if a target is also added.
        """
        prob = np.random.rand()

        if prob <= 0.6:  # Corner start
            max_row = self.height - 2
            max_col = self.width - 2
            corners = [(1, 1), (1, max_row), (max_row, 1), (max_row, max_col)]
            start = corners[np.random.randint(len(corners))]

        elif prob <= 0.8:  # Random start
            start_pos = list(zip(*np.where(self.maze == 0)))
            filtered_start = []
            for pos in start_pos:
                if pos[0] % 2 != 0 and pos[1] % 2 != 0:
                    filtered_start.append(pos)
            start_cell = np.random.choice(len(filtered_start))
            start = filtered_start[start_cell]

        else:  # Center start
            center_row = round((self.height - 1) / 2) + np.random.choice([1, -1])
            center_col = round((self.width - 1) / 2) + np.random.choice([1, -1])
            center = (center_row, center_col)
            start = center

        self.start = start

        if target:
            dist, _ = self.breadth_first_search(self.start)
            target = max(dist, key=dist.get)
            self.target = target

        self.vertex_representation()

    def place_door(
        self, door_dist: int, door_num: int
    ) -> tuple[tuple[int, int], tuple[int, int]]:
        """Places doors along a path.

        Args:
            door_dist: The starting location.
            door_num: The current door being placed in the batch.

        Returns:
            The placed door and the cell next to the door.
        """
        new_door = None
        new_door_cell = None

        cell_pos = self.current_target
        _, prev = self.breadth_first_search(cell_pos)
        path = self.create_path(prev, cell_pos, self.start)
        path_length = len(path)
        min_dim = min(self.height, self.width)

        if path_length < int(min_dim * 0.25):
            if self.verbose:
                print(f"\tDoor {door_num} could not be placed: Path too short")
            return new_door, new_door_cell

        start_idx = max(2, door_dist)
        if start_idx >= path_length - 3:
            if self.verbose:
                print(f"\tDoor {door_num} could not be placed: Too close to start")
            return new_door, new_door_cell

        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        for idx in range(start_idx, path_length - 1):
            new_door = path[idx]

            if new_door[0] % 2 == new_door[1] % 2:
                continue

            door_moves = []
            for dr, dc in moves:
                neighbor = (new_door[0] + dr, new_door[1] + dc)
                if self.maze_copy[neighbor] == 0:
                    door_moves.append((dr, dc))
            door_moves = set(door_moves)

            if door_moves == {(-1, 0), (1, 0)} or door_moves == {(0, -1), (0, 1)}:
                break

        new_door = path[idx]
        new_door_cell = path[idx + 1]
        self.maze_copy[new_door] = 1

        return new_door, new_door_cell

    def place_keys(
        self, door: tuple[int, int], batch: list[int]
    ) -> list[tuple[int, int]]:
        """Places keys in the maze and finds the closest key to the start.

        Args:
            door: The cell next to the last placed door.
            batch: The desired number of keys to place.

        Returns:
            The keys that were able to be placed.
        """
        new_keys = []
        next_target = None

        dist_start, _ = self.breadth_first_search(self.start)
        candidates = set(dist_start)
        candidates.discard(self.start)
        candidates.discard(door)

        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        dead_ends = []
        corners = []

        for candidate in candidates:
            open_cells = []
            for dr, dc in moves:
                neighbor = (candidate[0] + dr, candidate[1] + dc)
                if self.maze[neighbor] == 0:
                    open_cells.append((dr, dc))
            if len(open_cells) == 1:
                dead_ends.append(candidate)
            elif len(open_cells) == 2:
                open_cells = set(open_cells)
                if open_cells not in ({(-1, 0), (1, 0)}, {(0, -1), (0, 1)}):
                    corners.append(candidate)

        max_dist = 0
        first_key = None
        for cell in dead_ends:
            if dist_start[cell] > max_dist:
                max_dist = dist_start[cell]
                first_key = cell

        if first_key in dead_ends:
            dead_ends.remove(first_key)

        if first_key is None:
            for cell in corners:
                if dist_start[cell] > max_dist:
                    max_dist = dist_start[cell]
                    first_key = cell
            if first_key in corners:
                corners.remove(first_key)

        if first_key is None:
            if self.verbose:
                print("\tCould not find a valid key location")

            return new_keys, next_target

        new_keys = [first_key]
        dist_key, _ = self.breadth_first_search(first_key)

        pool = dead_ends + corners
        if batch - 1 > 0:
            dist_cell = [(dist_key[cell], cell) for cell in pool]
            dist_cell.sort()
            num_keys = min(batch - 1, len(dead_ends))
            new_keys.extend(dist_cell[i][1] for i in range(num_keys))

        min_dist = float("inf")
        for cell in new_keys:
            dist = dist_start[cell]
            if dist < min_dist:
                min_dist = dist
                next_target = cell

        self.current_target = next_target

        return new_keys

    def make_batches(self) -> None:
        """Creates batches for door/key pairs."""
        if self.graph_type is None:
            low = 1
            high = self.max_doors + 1
        elif self.graph_type == "n":
            low = max(1, round(0.75 * self.max_doors))
            high = self.max_doors + 1
        elif self.graph_type == "w":
            low = 1
            high = max(2, round(0.25 * self.max_doors)) + 1

        num_batches = np.random.randint(low, high)

        if num_batches == 1:
            self.batches.append(self.max_doors)
            return

        parts = np.random.choice(
            (range(1, self.max_doors)), size=num_batches - 1, replace=False
        )
        parts = np.sort(parts)

        prev = 0
        for part in parts:
            self.batches.append(int(part - prev))
            prev = part

        self.batches.append(int(self.max_doors - prev))
        np.random.shuffle(self.batches)

    def door_key_maze(
        self, max_doors: int = None, graph_type: str = None, verbose: bool = False
    ) -> None:
        """Places batches of doors and keys based on the max number of doors.

        Args:
            max_doors: The max number of doors.
            graph_type: Influences the number of batches.
            verbose: Displays information when doors/keys are being placed
            
        Raises:
            RuntimeError: If walls are removed before doors/keys are placed.
        """
        if self.removed_walls:
            raise RuntimeError("Walls cannot be removed before placing doors and keys")

        if self.start or self.target is None:
            self.start_and_target()

        self.batches = []
        self.max_doors = max_doors or min(self.height, self.width) // 2
        self.graph_type = graph_type
        self.verbose = verbose

        doors = []
        keys = []
        self.make_batches()
        self.current_target = self.target
        skip_batches = False

        for batch in self.batches:
            if skip_batches:
                if self.verbose:
                    print("Skipping remaining batches")
                break

            if self.verbose:
                print(f"Batch: {batch}")

            new_doors = []
            door_cells = []
            door_dist = max(self.height, self.width) // (batch + 1)

            for _ in range(batch):
                self.maze_copy = self.maze.copy()
                door, door_cell = self.place_door(door_dist, len(new_doors) + 1)
                if door is None:
                    break
                new_doors.append(door)
                door_cells.append(door_cell)
                self.current_target = door_cell
                self.maze = self.maze_copy

            if not new_doors:
                if self.verbose:
                    print("Skipping remaining batches")
                break

            if len(new_doors) < batch:
                if self.verbose:
                    print(f"\tReducing batch size to {len(new_doors)}")
                batch = len(new_doors)

            while True:
                new_keys = self.place_keys(door_cells[-1], batch)

                if len(new_keys) == batch:
                    doors.extend(new_doors[:batch])
                    keys.extend(new_keys[:batch])
                    if self.verbose:
                        if len(new_doors) == 1:
                            print(f"\tPlaced {len(new_doors)} door/key")
                        else:
                            print(f"\tPlaced {len(new_doors)} doors/keys")
                    break

                if batch > 1 and self.verbose:
                    print(f"\tNot enough keys: Reducing batch to {batch-1}")

                batch -= 1
                if batch == 0:
                    door_to_remove = new_doors.pop(batch)
                    self.maze[door_to_remove] = 0
                    door_cells.pop(batch)
                    skip_batches = True
                    break

                door_to_remove = new_doors.pop(batch)
                self.maze[door_to_remove] = 0
                door_cells.pop(batch)

        self.doors = doors
        self.keys = keys
        self.labels = np.arange(1, len(self.doors) + 1)
        self.label_rng.shuffle(self.labels)
        self.vertex_representation()

    def key_maze(self, keys: int = None, target: bool = False) -> None:
        """Places only keys uniformly around the map.
        
        Args:
            keys: Determines the number of keys placed.
            target: Determines if a target is placed along with the start.
        """

        if self.start is None:
            self.start_and_target(target)

        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        dead_ends = []

        if self.start:
            dist_start, _ = self.breadth_first_search(self.start)
        else:
            dist_start, _ = self.breadth_first_search((1,1))

        candidates = set(dist_start)
        candidates.discard(self.start)
        candidates.discard(self.target)
        
        for candidate in candidates:
            open_cells = []
            for dr, dc in moves:
                neighbor = (candidate[0] + dr, candidate[1] + dc)
                if self.maze[neighbor] == 0:
                    open_cells.append((dr, dc))
            if len(open_cells) == 1:
                dead_ends.append(candidate)

        num_dead_ends = np.arange(len(dead_ends))
        if keys is None:
            keys = len(dead_ends) // 4
        if keys > len(dead_ends):
            keys = len(dead_ends)
        dead_ends_idx = np.random.choice(num_dead_ends, size=keys, replace=False)
        self.keys = [dead_ends[idx] for idx in dead_ends_idx]
        self.labels = np.arange(1, len(self.keys) + 1)
        self.label_rng.shuffle(self.labels)
        self.vertex_representation()

    def open_maze(self, open_walls: float = 0.05) -> None:
        """Removes a percentage of candidate walls from the maze.

        Args:
            open_walls: The percent of candidate walls to remove.
        """
        candidates = set()
        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]

        for row in range(1, self.height - 1):
            for col in range(1, self.width - 1):
                cell = (row, col)

                if self.maze[cell] == 0 or cell in self.doors:
                    continue
                door_count = 0

                if any((row + dr, col + dc) in self.doors for dr, dc in moves):
                    continue

                dirs = []
                for dr, dc in moves:
                    neighbor = (row + dr, col + dc)
                    if self.maze[neighbor] == 0:
                        dirs.append((dr, dc))
                open_dirs = set(dirs)
                if len(open_dirs) != 2:
                    continue
                if open_dirs in ({(-1, 0), (1, 0)}, {(0, -1), (0, 1)}):
                    candidates.add((row, col))

        if not candidates:
            return

        num_candidates = len(candidates)
        num_walls = int(min(num_candidates, np.ceil(open_walls * num_candidates)))

        candidates = list(candidates)
        self.open_rng.shuffle(candidates)

        self.walls_removed = []
        invalid = set()

        for candidate in candidates:
            if candidate in invalid:
                continue
            row, col = candidate
            if len(self.walls_removed) >= num_walls:
                break
            self.walls_removed.append(candidate)
            for dr, dc in moves:
                neighbor = (row + dr, col + dc)
                if neighbor in candidates:
                    invalid.add(neighbor)

        wall_rows, wall_cols = zip(*self.walls_removed)
        self.maze[list(wall_rows), list(wall_cols)] = 0
        self.removed_walls = True
        self.vertex_representation()

    def infeasible_maze(self, add_walls: int = 1) -> None:
        """Places one random wall which may make the map infeasible."""
        self.walls_added = []
        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]

        for _ in range(add_walls):
            candidates = set(zip(*np.where(self.maze == 0)))
            candidates.discard(self.start)
            candidates.discard(self.target)

            hallways = []
            for row, col in candidates:
                if row % 2 != 0 and col % 2 != 0:
                    continue
                dirs = []
                for dr, dc in moves:
                    neighbor = (row + dr, col + dc)
                    if self.maze[neighbor] == 0:
                        dirs.append((dr, dc))
                dirs = set(dirs)
                if dirs in ({(-1, 0), (1, 0)}, {(0, -1), (0, 1)}):
                    hallways.append((row, col))

            if not hallways:
                continue

            index = self.infeasible_rng.choice(len(hallways))
            self.walls_added.append(hallways[index])

        if self.walls_added:
            wall_rows, wall_cols = zip(*self.walls_added)
            self.maze[list(wall_rows), list(wall_cols)] = 1
        self.vertex_representation()

    def merge_partition(self) -> None:
        """Creates a simple partition of free-space cells and walls."""
        self.partitions = []
        self.obstacles = []
        seen = set()
        exclude = {self.start, self.target} | set(self.doors) | set(self.keys)

        for row in range(self.height):
            for col in range(self.width):
                cell = (row, col)

                if cell in seen or cell in exclude:
                    continue

                seen.add(cell)
                group = [cell]
                value = self.maze[cell]

                current = cell
                while current[1] < self.width - 1:
                    right = (current[0], current[1] + 1)
                    if self.maze[right] != value or right in seen or right in exclude:
                        break
                    group.append(right)
                    seen.add(right)
                    current = right

                if len(group) == 1:
                    current = cell
                    while current[0] < self.height - 1:
                        down = (current[0] + 1, current[1])
                        if self.maze[down] != value or down in seen or down in exclude:
                            break
                        group.append(down)
                        seen.add(down)
                        current = down
                if value == 0:
                    self.partitions.append(group)
                else:
                    self.obstacles.append(group)

    def center(self, cell: tuple[int, int]) -> tuple[float, float]:
        """Finds the center of a cell.

        Args:
            cell: The location of the cell, (row, column)

        Returns:
            The location of the cell center, (x, y)
        """
        row, col = cell
        x_coords = []
        y_coords = []
        moves = [(0, 0), (1, 0), (0, 1), (1, 1)]

        for dr, dc in moves:
            x_coords.append(self.maze_x_coords[row + dr, col + dc])
            y_coords.append(self.maze_y_coords[row + dr, col + dc])

        return (sum(x_coords) / 4, sum(y_coords) / 4)

    def cell_corners(
        self, cell: list[tuple[int, int]]
    ) -> tuple[list[float], list[float]]:
        """Finds the x and y-coordinates of the corners of a cell.

        Args:
            cell: The location of the cell, (row, column)

        Returns:
            The coordinates of the corners of a cell, (xs, ys)
        """
        x_coords = [
            self.maze_x_coords[cell[0][0], cell[0][1]],
            self.maze_x_coords[cell[0][0], cell[0][1] + 1],
            self.maze_x_coords[cell[0][0] + 1, cell[0][1] + 1],
            self.maze_x_coords[cell[0][0] + 1, cell[0][1]],
        ]
        y_coords = [
            self.maze_y_coords[cell[0][0], cell[0][1]],
            self.maze_y_coords[cell[0][0], cell[0][1] + 1],
            self.maze_y_coords[cell[0][0] + 1, cell[0][1] + 1],
            self.maze_y_coords[cell[0][0] + 1, cell[0][1]],
        ]

        return x_coords, y_coords

    def segment_corners(
        self, segment: list[tuple[int, int]]
    ) -> tuple[list[float], list[float]]:
        """Calculates the corners of a list of cells that form a segment.

        Args:
            segment: The list of cells that make up a give segment.

        Returns:
            The (xs, ys) of the corners of a segment
        """
        rows = []
        cols = []
        if len(segment) == 1:
            min_row = max_row = segment[0][0]
            min_col = max_col = segment[0][1]
        else:
            rows = [cell[0] for cell in segment]
            cols = [cell[1] for cell in segment]
            min_row = min(rows)
            max_row = max(rows)
            min_col = min(cols)
            max_col = max(cols)

        x0 = self.maze_x_coords[min_row, min_col]
        x1 = self.maze_x_coords[min_row, max_col + 1]
        x2 = self.maze_x_coords[max_row + 1, max_col + 1]
        x3 = self.maze_x_coords[max_row + 1, min_col]

        y0 = self.maze_y_coords[min_row, min_col]
        y1 = self.maze_y_coords[min_row, max_col + 1]
        y2 = self.maze_y_coords[max_row + 1, max_col + 1]
        y3 = self.maze_y_coords[max_row + 1, min_col]

        x_min = min(x0, x1, x2, x3)
        x_max = max(x0, x1, x2, x3)
        y_min = min(y0, y1, y2, y3)
        y_max = max(y0, y1, y2, y3)

        x_coords = [x_min, x_max, x_max, x_min]
        y_coords = [y_min, y_min, y_max, y_max]

        return x_coords, y_coords

    def edge_list(self) -> None:
        """Creates a list of edges between cells."""
        exclude = {self.start, self.target} | set(self.doors) | set(self.keys)
        if self.cell_type != "j" and self.partition:
            self.merge_partition()
        else:
            self.partitions = []
            self.obstacles = []
            for row in range(self.height):
                for col in range(self.width):
                    cell = (row, col)
                    if cell in exclude:
                        continue
                    if self.maze[cell] == 0:
                        self.partitions.append([cell])
                    else:
                        self.obstacles.append([cell])

        if self.start:
            self.node_cells["s"] = [self.start]
        if self.target:
            self.node_cells["t"] = [self.target]
        if self.doors:
            for idx, door in enumerate(self.doors):
                self.node_cells[f"d{self.labels[idx]}"] = [door]
        if self.keys:
            for idx, key in enumerate(self.keys):
                self.node_cells[f"k{self.labels[idx]}"] = [key]
        for idx, partition in enumerate(self.partitions, start=1):
            key = f"c{idx}"
            self.node_cells[key] = (
                [partition] if isinstance(partition, tuple) else partition
            )

        self.edges = []
        moves = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        door_set = set(self.doors)
        key_set = set(self.keys)
        seen = set()
        partition_map = np.zeros((self.height, self.width), dtype=int)
        for id, partition in enumerate(self.partitions, start=1):
            for cell in partition:
                partition_map[cell] = id

        for node, cells in self.node_cells.items():
            for cell in cells:
                seen.add(cell)
                cell_partition = partition_map[cell]
                for dr, dc in moves:
                    neighbor = (cell[0] + dr, cell[1] + dc)

                    if neighbor in seen:
                        continue

                    if self.maze[neighbor] == 1 and neighbor not in door_set:
                        continue

                    if neighbor == self.start:
                        self.edges.append((node, "s"))
                    elif neighbor == self.target:
                        self.edges.append((node, "t"))
                    elif neighbor in door_set:
                        for idx, door in enumerate(self.doors):
                            if neighbor == door:
                                self.edges.append((node, f"d{self.labels[idx]}"))
                    elif neighbor in key_set:
                        for idx, key in enumerate(self.keys):
                            if neighbor == key:
                                self.edges.append((node, f"k{self.labels[idx]}"))
                    else:
                        neighbor_partition = partition_map[neighbor]
                        if (
                            neighbor_partition != 0
                            and neighbor_partition != cell_partition
                        ):
                            self.edges.append((node, f"c{neighbor_partition}"))

    def vertex_representation(self) -> None:
        """Calculates the coordinate locations of all nodes."""
        self.edge_list()
        self.nodes = {}
        self.walls = []

        if self.cell_type != "j":
            for node, cells in self.node_cells.items():
                coords = self.segment_corners(cells)
                self.nodes[node] = coords

            for obstacle in self.obstacles:
                coords = self.segment_corners(obstacle)
                self.walls.append(coords)

        else:
            for node, cell in self.node_cells.items():
                coords = self.cell_corners(cell)
                self.nodes[node] = coords

            for obstacle in self.obstacles:
                coords = self.cell_corners(obstacle)
                self.walls.append(coords)

    def plot_maze(self) -> None:
        """Creates a plot of the maze and all of the added elements."""
        if not self.nodes:
            self.vertex_representation()

        _, self.maze_plot = plt.subplots()
        plt.rcParams["font.family"] = "cm"
        plt.rcParams["font.family"] = "serif"

        if self.width == self.height:
            self.maze_plot.set_aspect("equal")

        self.maze_plot.set_xlim(np.min(self.maze_x_coords), np.max(self.maze_x_coords))
        self.maze_plot.set_ylim(np.min(self.maze_y_coords), np.max(self.maze_y_coords))
        self.maze_plot.axis("off")

        for node, coords in self.nodes.items():
            node_type = node[0]
            value = node[1:]
            x = coords[0]
            y = coords[1]
            if node_type == "s":
                self.maze_plot.fill(x, y, color="#b8daf7", ec="#014c63", zorder=3)
                self.maze_plot.text(
                    sum(x) / 4,
                    sum(y) / 4,
                    "s",
                    color="#014c63",
                    ha="center",
                    va="center",
                )
            elif node_type == "t":
                self.maze_plot.fill(x, y, color="#c7dab6", ec="#3b5828", zorder=3)
                self.maze_plot.text(
                    sum(x) / 4,
                    sum(y) / 4,
                    "t",
                    color="#3b5828",
                    ha="center",
                    va="center",
                )
            elif node_type == "d":
                self.maze_plot.fill(x, y, color="#ff9292", ec="#890000", zorder=3)
                self.maze_plot.text(
                    sum(x) / 4,
                    sum(y) / 4,
                    rf"$\mathcal{{D}}_{{{value}}}$",
                    color="#890000",
                    ha="center",
                    va="center",
                )
            elif node_type == "k":
                self.maze_plot.fill(x, y, color="#f4e59a", ec="#8b7000", zorder=3)
                self.maze_plot.text(
                    sum(x) / 4,
                    sum(y) / 4,
                    rf"$\mathcal{{K}}_{{{value}}}$",
                    color="#8b7000",
                    ha="center",
                    va="center",
                )
            elif node_type == "c":
                self.maze_plot.fill(x, y, color="#ebf3fb", zorder=1)
        for wall in self.walls:
            x_coords, y_coords = wall
            self.maze_plot.fill(x_coords, y_coords, color="#484848", zorder=2)

    def plot_graph(self) -> None:
        """Creates a plot of the graph representation of the maze."""
        if not self.nodes:
            self.vertex_representation()

        _, self.graph_plot = plt.subplots()
        self.graph_plot.set_aspect("equal")
        self.graph_plot.axis("off")

        centers = {}
        for node, coords in self.nodes.items():
            x, y = coords
            centers[node] = (sum(x) / 4, sum(y) / 4)

        for edge in self.edges:
            node_1, node_2 = edge
            coords_1 = centers[node_1]
            coords_2 = centers[node_2]
            x_coords = [coords_1[0], coords_2[0]]
            y_coords = [coords_1[1], coords_2[1]]
            self.graph_plot.plot(x_coords, y_coords, color="k", lw=1, zorder=1)

        cell_width = np.mean(np.diff(self.maze_x_coords[0, :]))
        cell_height = np.mean(np.diff(self.maze_y_coords[:, 0]))
        radius = 0.4 * min(cell_width, cell_height)

        for node, center in centers.items():
            node_type = node[0]
            x, y = center
            if len(node) > 1:
                value = node[1:]
            if node_type == "s":
                cell = Circle((x, y), radius, fc="#b8daf7", ec="k", zorder=3)
                self.graph_plot.add_patch(cell)
                self.graph_plot.text(
                    x, y, "s", color="#014c63", ha="center", va="center"
                )
            elif node_type == "t":
                cell = Circle((x, y), radius, fc="#c7dab6", ec="k", zorder=3)
                self.graph_plot.add_patch(cell)
                self.graph_plot.text(
                    x, y, "t", color="#1b1b1b", ha="center", va="center"
                )
            elif node_type == "d":
                cell = Circle((x, y), radius, fc="#ff9292", ec="k", zorder=3)
                self.graph_plot.add_patch(cell)
                self.graph_plot.text(
                    x,
                    y,
                    rf"$\mathcal{{D}}_{{{value}}}$",
                    color="#890000",
                    ha="center",
                    va="center",
                )
            elif node_type == "k":
                cell = Circle((x, y), radius, fc="#f4e59a", ec="k", zorder=3)
                self.graph_plot.add_patch(cell)
                self.graph_plot.text(
                    x,
                    y,
                    rf"$\mathcal{{K}}_{{{value}}}$",
                    color="#8b7000",
                    ha="center",
                    va="center",
                )
            elif node_type == "c":
                cell = Circle((x, y), radius, fc="#ebf3fb", ec="k", zorder=3)
                self.graph_plot.add_patch(cell)


if __name__ == "__main__":
    plt.close("all")
    maze = Maze((10, 10))
    print("Door and Key Seed: ", maze.seed)  # For reproducibility
    maze.door_key_maze()
    maze.open_maze()
    maze.infeasible_maze(3)
    maze.plot_maze()
    maze.plot_graph()
    plt.show()

    maze = Maze((10, 10))
    print("Key Seed: ", maze.seed) # For reproducibility
    maze.key_maze(target=True)
    maze.plot_maze()
    maze.plot_graph()
    plt.show()
