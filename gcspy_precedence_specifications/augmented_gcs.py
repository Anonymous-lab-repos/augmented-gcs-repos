import copy
import networkx as nx
from pydrake.planning import GcsTrajectoryOptimization

""" 
Variable names notations:
gcs: graph of convex sets
raw_gcs: a simplified version of gcs, a 2d lists that contains
         a list of regions and a list of edges 
gnx: shadow of raw_gcs in networkx format

Purpose of raw_gcs: instead of modifying a pydrake gcs object
                    modify raw_gcs is computationally cheaper.
Purpose of gnx: we use networkx's has_path() to perform DFS.
"""


# Helper Functions
def raw_gcs_to_gnx(raw_gcs):
    gnx = nx.DiGraph()
    for i, region in enumerate(raw_gcs[0]):
        gnx.add_node(i, vertex=region)
    gnx.add_edges_from(raw_gcs[1])
    return gnx


def find_accessible(gnx, source_node, remained):
    """
    This function finds what nodes in the remained set can be
    accessed from source node.
    """
    accessible = []
    for node in remained:
        if nx.has_path(gnx, source_node, node):
            accessible.append(node)
    return accessible


def open_door_raw_gcs(raw_gcs, key, task_dict):
    """
    task_dict should be constructed as:
        {key_i: [door_i, cell, cell, ...],
         key_i+1: [door_i+1, cell, cell, ...],
         ...}
    key_i is the index of the i_th key;
    door_i is the index of the i_th door, followed by indices of
        cells adjacent to door_i;
    key_i "opens" door_i
    """
    reward = task_dict[key]
    door = reward[0]
    for other in reward[1:]:
        raw_gcs[1].append((door, other))
        raw_gcs[1].append((other, door))


# ===================================================================
# ========================= Augmented GCS ===========================
# ===================================================================
class Node:
    """
    A node is used to carry information of each subgraph when we build
    augmented GCS. Each node will contain all information of a subgraph,
    including:
        gnx:              refer to explanation at top of this script
        subgraph:         a gcs subgraph
        subgraph_id:      an integer, tracks total number of subgraphs
        obtained:         a set that records what keys are collected
        remained:         a set that records what keys are not yet collected
        accessible:       a set that records what keys are accessible
        target_reachable: a boolean that shows whether the current subgraph
                          exists a path to the target
    """
    def __init__(self, gnx, subgraph, subgraph_id, obtained,
                 remained, accessible, target_reachable=False):
        self.gnx = gnx
        self.subgraph = subgraph
        self.obtained = obtained
        self.remained = remained
        self.accessible = accessible
        self.subgraph_id = subgraph_id
        self.target_reachable = target_reachable
        self.children = []

    def __repr__(self):
        return (f"Node(ID={self.subgraph_id}, obtained={set(self.obtained)},"
                f"remained={self.remained}, accessible={self.accessible},"
                f"target reachable={self.target_reachable})")


def generate_aug_gcs(gnx, raw_gcs, source, target, target_set, task_dict, order, bezier=True):
    """
    This function generates an augmented GCS and a tree structure that stores
    information of each subgraph in the augmented GCS.

    Args:
        gnx:
            refer to explanation at top of this script
        raw_gcs:
            a nested list [[regions], [edges]]
            -- regions: a list of polytopes
            -- edges:   a list of tuples
        source:
            index of source vertex in the gcs
        target:
            index of target vertex in the gcs
        target_set:
            the target vertex set, a polytope
        task_dict:
            a dictionary that tells how we "open doors" when keys are collected
        order:
            order of Bezier polynomial curve
        bezier:
            a flag to indicate whether to produce Bezier GCS or linear GCS result
    Returns:
        layers:
            a nested list with length = numbers of keys. n-th list contains
            all nodes/subgraphs with n-element obtained set.
        aug_gcs:
            augmented GCS

    Steps for constructing an augmented GCS: refers to the paper algorithm
    """
    # Initialization
    layers = []
    subgraph_id = 0
    obtained = set()
    remained = set(task_dict.keys())
    print('Keys in the environment: ', remained)

    # Initialize merged target and base GCS
    aug_gcs = GcsTrajectoryOptimization(2)
    merged_target = aug_gcs.AddRegions([target_set], [],
                                       order=order, name='merged_target')
    base_gcs = aug_gcs.AddRegions(raw_gcs[0], raw_gcs[1], order, name='G{}')

    root = Node(
        gnx,
        base_gcs,
        subgraph_id,
        obtained,
        remained,
        accessible=find_accessible(gnx, source, remained)
    )
    layers.append([root])

    # Check if base gcs is target reachable, if true then create an edge to merged target set
    if nx.has_path(gnx, source, target):
        root.target_reachable = True
        aug_gcs.AddEdges(base_gcs, merged_target, edges_between_regions=[(target, 0)])

    # Start building augmented GCS from layer 1
    for i in range(1, len(task_dict)+1):
        print("\n=== Layer", i, "===")
        prev_layer = layers[-1]
        new_nodes_dict = {}

        for parent in prev_layer:
            print("Parent obtained:", parent.obtained, "remained:", parent.remained)

            for key in parent.accessible:
                print("   Choose key:", key)

                if key in parent.obtained:
                    print("     Skipped (already obtained)")
                    continue

                # Copy state
                new_obtained = parent.obtained | {key}
                new_remained = parent.remained.copy()

                if key not in new_remained:
                    print("     ⚠️ Key not in remained, skipping to avoid error")
                    continue
                new_remained.remove(key)

                # Create updated gcs and gnx
                temp_raw_gcs = copy.deepcopy(raw_gcs)
                for obtained_keys in new_obtained:
                    open_door_raw_gcs(temp_raw_gcs, obtained_keys, task_dict)
                temp_gnx = raw_gcs_to_gnx(temp_raw_gcs)
                new_accessible = find_accessible(temp_gnx, source, new_remained)

                # Debug dead-ends
                if not new_accessible and new_remained:
                    print("     ⚠️ Dead end reached.")
                    print("        Obtained:", new_obtained)
                    print("        Remained:", new_remained)

                # State signature serves as a unique tag of a node/subgraph, used to
                # avoid repeated node/subgraph
                state_signature = (frozenset(new_obtained), frozenset(new_remained))

                if state_signature not in new_nodes_dict:
                    subgraph_id = subgraph_id + 1
                    # Merge new subgraph into augmented GCS
                    subgraph_name = 'G' + str(new_obtained)
                    temp_gcs = aug_gcs.AddRegions(temp_raw_gcs[0], temp_raw_gcs[1], order, name=subgraph_name)
                    print("     ➕ Create a new subgraph: ", subgraph_name)

                    # Add edge between 2 subgraphs
                    if bezier:
                        aug_gcs.AddEdges(parent.subgraph, temp_gcs, subspace=raw_gcs[0][key])
                    else:
                        aug_gcs.AddEdges(parent.subgraph, temp_gcs, edges_between_regions=[(key, key)])
                    print('     Added edge between: ', parent.subgraph.name(), ' and ',
                          temp_gcs.name(), ' through vertex', key)

                    new_node = Node(
                        temp_gnx,
                        temp_gcs,
                        subgraph_id,
                        new_obtained,
                        new_remained,
                        new_accessible
                    )
                    new_nodes_dict[state_signature] = new_node

                    # target reachable
                    if nx.has_path(temp_gnx, source, target):
                        new_node.target_reachable = True
                        aug_gcs.AddEdges(temp_gcs, merged_target, edges_between_regions=[(target, 0)])

                else:
                    new_node = new_nodes_dict[state_signature]
                    print("     ♻️ Subgraph needed already existed: ", new_node.subgraph.name())
                    # Still needs to add edges even though no new node is created, add edges to this node
                    if bezier:
                        aug_gcs.AddEdges(parent.subgraph, new_node.subgraph, subspace=raw_gcs[0][key])
                    else:
                        aug_gcs.AddEdges(parent.subgraph, new_node.subgraph, edges_between_regions=[(key, key)])
                    print('     Added edge between: ', parent.subgraph.name(), ' and ',
                          new_node.subgraph.name(), ' through vertex', key)

                parent.children.append(new_node)

        layers.append(list(new_nodes_dict.values()))

    return layers, aug_gcs
