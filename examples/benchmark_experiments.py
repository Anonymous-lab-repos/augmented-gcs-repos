import time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap

from pydrake.geometry.optimization import HPolyhedron
from gcspy_precedence_specifications import augmented_gcs as ag
from gcspy_precedence_specifications import maze_generator as mg
from gcspy_precedence_specifications import utils


size = 5
pairs = 3
knock = 0

SEED = np.random.randint(0, 2**32, dtype=np.uint32)

print("Seed:", SEED)
maze_nodes, maze_edges = mg.generate_map(
    num_rows=size,
    num_cols=size,
    seed=SEED,
    max_doors=pairs,
    graph_type=None,
    open_walls=knock,
    cell_type='s',
    width=1.0,
    height=1.0,
    plot=True,
    infeasible=False
)

# Convert generated maze to GCS
regions, edges, task_dict, task_dict_str = utils.maze_to_raw_gcs(maze_nodes, maze_edges)
raw_gcs = [regions, edges]
gnx = ag.raw_gcs_to_gnx(raw_gcs)

# Construct augmented GCS
start_time1 = time.time()
layers, aug_gcs = ag.generate_aug_gcs(gnx, raw_gcs, 0, 1, target_set, task_dict, 4)
end_time1 = time.time()
print("Time taken to construct gcs: ", end_time1 - start_time1)

# Configure source, target, and cost
target_set = HPolyhedron.MakeBox([maze_nodes['t'][0][0], maze_nodes['t'][1][0]],
                                 [maze_nodes['t'][0][2], maze_nodes['t'][1][2]])
source_set = HPolyhedron.MakeBox([maze_nodes['s'][0][0], maze_nodes['s'][1][0]],
                                 [maze_nodes['s'][0][2], maze_nodes['s'][1][2]])
source = aug_gcs.AddRegions([source_set], order=0, h_min=0.0, h_max=0, name="source")
source_to_main = aug_gcs.AddEdges(source, aug_gcs.GetSubgraphs()[1], edges_between_regions=[(0, 0)])
target = aug_gcs.GetSubgraphs()[0]
aug_gcs.AddPathLengthCost()

# Solve the maze
start_time2 = time.time()
res = aug_gcs.SolvePath(source, target)
end_time2 = time.time()

# Max width is the maximum number of subgraphs in any layer of the augmented GCS
max_width = 0
for i in layers:
    if len(i) > max_width:
        max_width = len(i)

# Print out results
print('Number of cells: ', aug_gcs.graph_of_convex_sets().num_vertices())
print('Number of edges: ', aug_gcs.graph_of_convex_sets().num_edges())
print('Number of keys: ', len(task_dict))
print("Time taken to construct gcs: ", end_time1 - start_time1)
print("Time taken to solve: ", end_time2 - start_time2)
print('Max layer width: ', max_width)
# print('Rounded cost: ', res[1]['rounded_cost'])
# print('Optimality gap: ', (res[1]['relaxation_cost'] - res[1]['rounded_cost'])/res[1]['rounded_cost'])
print('Seed: ', SEED)

# Plot the trajectory
traj = res[0]
times = np.linspace(traj.start_time(), traj.end_time(), 5000)
waypoints = np.squeeze([traj.value(t) for t in times]).T

x, y = waypoints

points = np.column_stack([x, y]).reshape(-1, 1, 2)
segments = np.concatenate([points[:-1], points[1:]], axis=1)
t = np.linspace(0, 1, len(x))

start_color = utils.darken("#b8daf7", 0.7)
end_color = utils.darken("#c7dab6", 0.7)
custom_cmap = LinearSegmentedColormap.from_list("custom_grad", [start_color, end_color])

lc = LineCollection(
    segments,
    cmap=custom_cmap,
    norm=plt.Normalize(t.min(), t.max())
)
lc.set_array(t)
lc.set_linewidth(3)

fig, ax = plt.subplots()
ax.add_collection(lc)
ax.autoscale()
ax.set_aspect('equal')
# plt.savefig('workflow4.svg', bbox_inches='tight')
plt.show()
