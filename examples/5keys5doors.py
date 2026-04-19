import time
import numpy as np
from pydrake.geometry.optimization import (
    GraphOfConvexSetsOptions,
    HPolyhedron,
    Point
)
from gcspy_precedence_specifications import augmented_gcs as ag
from gcspy_precedence_specifications import utils


# Solve for Bezier GCS or linear GCS
Bezier = True
# Construct the environment
region_specs = [
    ([5, 2.5],  [5, 2.5],    "s"),
    ([6, 0.5],  [7, 1.5],    "K1"),
    ([3, 3.5],  [4, 4.5],    "K2"),
    ([0.5,0.5], [1.5, 1.5],  "K3"),
    ([8.5,0.5], [9.5, 1.5],  "K4"),
    ([3, 6],    [4, 7],      "K5"),
    ([2, 0.5],  [2.5, 1.5],  "D1"),
    ([7.5, 6],   [8, 7],     "D2"),
    ([8.5, 2],   [9.5, 2.5], "D3"),
    ([0.5, 5],   [1.5, 5.5], "D4"),
    ([8.5, 7.5], [9.5, 8],   "D5"),
    ([0.5, 8.5], [1.5, 9.5], "t"),
    ([0, 0],    [2, 5],      "C1"),
    ([2.5, 0],   [7.5, 5],   "C2"),
    ([5, 5],    [7.5, 7.5],  "C3"),
    ([0, 5.5],  [4.5, 7.5],  "C4"),
    ([8, 0],    [10, 2],     "C5"),
    ([8, 2.5],  [10, 7.5],   "C6"),
    ([0, 8],    [10, 10],    "C7"),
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

edges.append((0, 13))
edges.append((13, 0))    # source <-> c2
edges.append((12, 3))
edges.append((3, 12))    # c1 <-> k3
edges.append((13, 2))
edges.append((2, 13))    # c2 <-> k2
edges.append((13, 1))
edges.append((1, 13))    # c2 <-> k1
edges.append((13, 14))
edges.append((14, 13))   # c2 <-> c3
edges.append((15, 5))
edges.append((5, 15))    # c4 <-> k5
edges.append((16, 4))
edges.append((4, 16))    # c5 <-> k4
edges.append((18, 11))
edges.append((11, 18))   # c7 <-> goal

# Refers to augmented_gcs.py -> open_door_raw_gcs() on how to construct task_dict
task_dict = {1: [6, 12, 13], 2: [7, 14, 17], 3: [8, 16, 17], 4: [9, 12, 15], 5: [10, 17, 18]}
raw_gcs = [regions, edges]
gnx = ag.raw_gcs_to_gnx(raw_gcs)

# Construct augmented GCS
start_time_ag = time.time()
layers, aug_gcs = ag.generate_aug_gcs(gnx, raw_gcs, 0, 11, target_set, task_dict, 5, Bezier)
end_time_ag = time.time()
construction_time = end_time_ag - start_time_ag
print('')
for i in layers:
    print(i)

# Configure augmented GCS
start = np.array([5, 2.5])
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

# Plot a subgraph (node version) of the augmented GCS
utils.plot_subgraph(layers[-1][0].gnx, region_specs)

# Plot the graph of augmented GCS, where each node represents a subgraph
utils.plot_layers(layers)

# Plot results
background = ((-0.5, -0.5), 11, 11)
utils.plot_results(traj, result, region_specs, background, 5000)

print('Augmented GCS construction time: ', construction_time, 'sec.')
print("Augmented GCS solve time: ", solve_time, 'sec.')
