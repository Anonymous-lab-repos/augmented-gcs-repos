import time
import numpy as np
from pydrake.geometry.optimization import (
    HPolyhedron,
    Point
)
from gcspy_precedence_specifications import augmented_gcs as ag
from gcspy_precedence_specifications import utils

from zelda_dungeon_environment import region_specs, edges, task_dict

# Solve for Bezier GCS or linear GCS
Bezier = False
# Construct the environment
regions = []
target_set = None
for i, (bl, tr, name) in enumerate(region_specs):
    regions.append(HPolyhedron.MakeBox(bl, tr))
    if name == "t":
        target_set = HPolyhedron.MakeBox(bl, tr)

if not target_set:
    raise SystemExit("Target set is not found")

raw_gcs = [regions, edges]
gnx = ag.raw_gcs_to_gnx(raw_gcs)

# Construct augmented GCS
start_time_ag = time.time()
layers, aug_gcs = ag.generate_aug_gcs(gnx, raw_gcs, 0, 137, target_set, task_dict, 2, Bezier)
end_time_ag = time.time()
construction_time = end_time_ag - start_time_ag
print('')
for i in layers:
    print(i)

# Configure augmented GCS
start = np.array([6.0, 0.0])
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
print("Starts solving...")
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
background = ((-14, -1), 65, 49)
utils.plot_results(traj, result, region_specs, background, 5000)

print("Solver used:", result.get_solver_id().name())
