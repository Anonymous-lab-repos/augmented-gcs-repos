import time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from pydrake.geometry.optimization import (
    HPolyhedron,
    Point
)
from gcspy_precedence_specifications import augmented_gcs as ag
from gcspy_precedence_specifications import utils


# Solve for Bezier GCS or linear GCS
Bezier = True
# Construct the environment
region_specs = [
    ([4, 9],   [4, 9],   "s"),       # 0 source
    ([-2, 0],  [0, 2],   "K1"),      # 1 key1
    ([-2, 8],  [0, 10],  "K2"),      # 2 key2
    ([5, 4],   [7, 6],   "D1"),      # 3 door1
    ([7, 0],   [9, 2.1], "D2"),      # 4 door2
    ([9, 0],   [11, 2],  "t"),       # 5 target
    ([-2, 0],  [5, 10],  "C1"),      # 6 c1
    ([7, 2.1], [9, 10],  "C2"),      # 7 c2
]
regions = []
edges = []
target_set = None
for i, (bl, tr, name) in enumerate(region_specs):
    regions.append(HPolyhedron.MakeBox(bl, tr))
    if name == "t":
        target_set = HPolyhedron.MakeBox(bl, tr)

if not target_set:
    raise SystemExit("Target set is not found")

edges.append((0, 6))
edges.append((6, 0))  # source <-> c1
edges.append((1, 6))
edges.append((6, 1))  # k1 <-> c2
edges.append((2, 6))
edges.append((6, 2))  # k2 <-> c2

raw_gcs = [regions, edges]
gnx = ag.raw_gcs_to_gnx(raw_gcs)
# Refers to augmented_gcs.py -> open_door_raw_gcs() on how to construct task_dict
task_dict = {1: [3, 6, 7], 2: [4, 7, 5]}

# Construct augmented GCS
start_time_ag = time.time()
layers, aug_gcs = ag.generate_aug_gcs(gnx, raw_gcs, 0, 5, target_set, task_dict, 4, Bezier)
end_time_ag = time.time()
construction_time = end_time_ag - start_time_ag
print('')
for i in layers:
    print(i)

# Configure augmented GCS
start = np.array([4.0, 9.0])
source = aug_gcs.AddRegions([Point(start)], order=0, h_min=0.0, h_max=0, name="source")
source_to_main = aug_gcs.AddEdges(source, aug_gcs.GetSubgraphs()[1], edges_between_regions=[(0, 0)])
target = aug_gcs.GetSubgraphs()[0]

if Bezier:
    aug_gcs.AddPathContinuityConstraints(1)
    aug_gcs.AddPathContinuityConstraints(2)
    aug_gcs.AddPathEnergyCost()
    max_speed = 3
    aug_gcs.AddVelocityBounds(2 * [-max_speed], 2 * [max_speed])
    aug_gcs.AddTimeCost()
    aug_gcs.AddPathLengthCost()
else:
    # aug_gcs.AddTimeCost()
    aug_gcs.AddPathLengthCost()

# Solve augmented GCS
start_time_solve = time.time()
traj, result = aug_gcs.SolvePath(source, target)
end_time_solve = time.time()
solve_time = end_time_solve - start_time_solve

print('Augmented GCS construction time: ', construction_time, 'sec.')
print("Augmented GCS solve time: ", solve_time, 'sec.')

# Plot a subgraph (node version) of the augmented GCS
utils.plot_subgraph(layers[-1][0].gnx, region_specs)

# Plot the graph of augmented GCS, where each node represents a subgraph
utils.plot_layers(layers)

# Plot results
background = ((-2.5, -0.5), 14, 11)
utils.plot_results(traj, result, region_specs, background, 5000)

print("Solver used:", result.get_solver_id().name())
