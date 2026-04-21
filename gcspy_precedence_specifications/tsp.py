from pydrake.geometry.optimization import (
    HPolyhedron, VPolytope, GraphOfConvexSets, GraphOfConvexSetsOptions
)
from pydrake.solvers import L2NormCost, Binding, MosekSolver, ClarabelSolver
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial import ConvexHull
import random
import time
import itertools
from graphviz import Source
import os
import csv

import os
import csv

CSV_PATH = "results.csv"
FAILED_PATH = "failed.txt"

def append_result_row(
    csv_path,
    n,
    seed,
    num_vertices,
    num_edges,
    formation_time,
    relaxation_cost,
    relaxation_time,
    rounding_cost,
    rounding_time,
    optimality_gap,
    total_run_time,
):
    fieldnames = [
        "N",
        "Seed",
        "Vertices",
        "Edges",
        "FormationTime",
        "RelaxationCost",
        "RelaxationTime",
        "RoundingCost",
        "RoundingTime",
        "Optimality",
        "RunTime",
    ]

    file_exists = os.path.isfile(csv_path)

    with open(csv_path, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)

        if not file_exists:
            writer.writeheader()

        writer.writerow({
            "N": n,
            "Seed": seed,
            "Vertices": num_vertices,
            "Edges": num_edges,
            "FormationTime": formation_time,
            "RelaxationCost": relaxation_cost,
            "RelaxationTime": relaxation_time,
            "RoundingCost": rounding_cost,
            "RoundingTime": rounding_time,
            "Optimality": optimality_gap,
            "RunTime": total_run_time,
        })


def pastel_colors():
    colors = ['#F28B82','#F6A57A','#F8C471','#F9E79F','#A9DFBF','#76D7C4',
        '#7FDBFF','#85C1E9','#AAB7FF','#D2B4F2']

    plt.rcParams['axes.prop_cycle'] = plt.cycler(color=colors)

def rand_points(center, n_points=20, radius=0.05, rng=None):
    if rng is None:
        rng = np.random.default_rng()

    angles = np.sort(rng.uniform(0.0, 2.0 * np.pi, size=n_points))
    radii = radius * (0.7 + 0.6 * rng.random(n_points))

    pts = np.column_stack([
            center[0] + radii * np.cos(angles),
            center[1] + radii * np.sin(angles)
    ])
    return pts

def poly_vertices(n, seed):
    random.seed(seed)
    rng = np.random.default_rng(seed)

    xs = np.linspace(0.1, 0.9, n)
    ys = np.linspace(0.1, 0.9, n)

    grid = [(x, y) for x in xs for y in ys]
    chosen_centers = random.sample(grid, n)

    spacing = 1.0 / np.sqrt(n)

    vrep_list = []
    hrep_list = []

    for center in chosen_centers:
        jitter = 0.2 * spacing * (rng.random(2) - 0.5)
        c = np.array(center) + jitter
        
        scale = rng.uniform(0.5, 1.5)
        r = scale * 0.1 * spacing

        points = rand_points(c, radius=r, rng=rng)

        hull = ConvexHull(points)
        vrep_list.append(points[hull.vertices])

        vpoly = VPolytope(np.asfortranarray(points.T))
        poly = HPolyhedron(vpoly)

        hrep_list.append(poly)

    return vrep_list, hrep_list

def plot_poly(ax, vrep, hrep, edges=False):
    n = len(vrep)
    centers = []

    for i, v in enumerate(vrep):
        points = np.vstack([v, v[0]])
        ax.fill(points[:, 0], points[:, 1], edgecolor='black', linewidth=1.0)
        
        c = hrep[i].ChebyshevCenter()
        centers.append(c)

        ax.text(
            c[0], c[1], f"$\\mathcal{{K}}_{{{i+1}}}$", ha='center', va='center'
        )

    if edges :
        edges = [(i, j) for i in range(n) for j in range(i+1, n)]
        for (i, j) in edges:
            p1 = centers[i]
            p2 = centers[j]
            ax.plot(
                [p1[0], p2[0]], [p1[1], p2[1]], 'gray', linestyle="--", 
                linewidth=0.5, zorder=0
            )

    ax.set_aspect('equal')
    ax.axis('off')

def create_edge(graph, u, v, name):
    e = graph.AddEdge(u, v, name)
    xu = e.xu()
    xv = e.xv()
    m = len(xu)

    # Euclidean distance cost ||xu - xv||_2
    A = np.hstack([np.eye(m), -np.eye(m)])
    b = np.zeros(m)
    cost = L2NormCost(A, b)
    e.AddCost(Binding[L2NormCost](cost, np.concatenate([xu, xv])))

    # Euclidean distance squared cost (||xu - xv||_2)^2
    # diff = xu - xv
    # e.AddCost(diff.dot(diff))

    return graph

def create_subgraph(graph, hrep, id):
    vertices = []
    for idx, poly in enumerate(hrep, start=1):
        v = graph.AddVertex(poly, "K" + str(idx) + id)
        vertices.append(v)

    for i in range(len(vertices)):
        u = vertices[i]
        for j in range(i + 1, len(vertices)):
            v = vertices[j]
            graph = create_edge(graph, u, v, " ")
            graph = create_edge(graph, v, u, " ")

    return graph

def set_id(s):
    return "{" + ",".join(str(x) for x in sorted(s)) + "}"

def build_agcs(hrep):
    n = len(hrep)
    graph = GraphOfConvexSets()

    key_sets = list(itertools.product((0, 1), repeat=n))
    key_sets.pop(0)
    sorted_key_sets = sorted(key_sets, key=lambda x: sum(x))

    # Creates a list of sets that all contain {1} and orders the subgraphs by layer
    subgraphs = {}
    all_sets = []
    for key_set in sorted_key_sets:
        keys = set()
        for i, vertex in enumerate(reversed(list(key_set)), start = 1):
            if vertex == 1:
                keys.add(i)
        if 1 in keys:
            all_sets.append(keys)
            subgraphs.setdefault(sum(key_set), []).append(keys)

    subgraph_sets = {}
    ids = []
    for _, key_sets in subgraphs.items():
        for key_set in key_sets:
            parents = list(itertools.combinations(key_set, len(key_set) - 1))
            parent_sets = [set(parent) for parent in parents]
            id = "G" + set_id(key_set)
            subgraph_sets[frozenset(key_set)] = id
            for parent_set in parent_sets:
                key_id = next(iter(key_set - parent_set)) # Finds connecting key
                if parent_sets[0]:
                    if parent_set in all_sets:
                        if id not in ids:
                            graph = create_subgraph(graph, hrep, id)
                        ids.append(id)
                        name = "K" + str(key_id) + "G" + set_id(parent_set)
                        parent_key = graph.GetVertexByName(name)
                        key = graph.GetVertexByName("K" + str(key_id) + id)
                        graph = create_edge(graph, parent_key, key, "K" + str(key_id))
                else:
                    graph = create_subgraph(graph, hrep, id)

    source = graph.GetVertexByName("K1G" + set_id({1}))
    end_set = subgraphs[max(subgraphs.keys())][0]
    target = graph.GetVertexByName("K1G" + set_id(end_set))

    return graph, source, target


def plot_path(ax, path, result, color="b"):
    xs = []
    ys = []
    for e in path:
        p = result.GetSolution(e.xu())
        xs.append(p[0])
        ys.append(p[1])
    p_end = result.GetSolution(path[-1].xv())
    xs.append(p_end[0])
    ys.append(p_end[1])

    ax.plot(xs, ys, color=color, linewidth=2)
    ax.plot(xs, ys, linestyle='None', marker='o', markerfacecolor='white', 
            markeredgecolor='black', markeredgewidth=2)
        
########################################################################################

pastel_colors()
tot_start = time.time()

for n in [3, 5, 7, 9, 11]:
    success_count = 0
    while success_count < 100: 
        SEED = random.randint(0, 2**32)
        print(f"Seed: {SEED}")

        try:
            start_time = time.time()
            start = time.time()
            vrep, hrep = poly_vertices(n, seed=SEED)
            gcs, source, target = build_agcs(hrep)
            end = time.time()
            formation_time = end - start

            print(f"AGCS Construction Time: {end - start:.3f}s")
            print(f"Vertices: {gcs.num_vertices()}")
            print(f"Edges: {gcs.num_edges()}")

            options = GraphOfConvexSetsOptions()
            options.convex_relaxation = True
            options.preprocessing = False # Required to avoid memory leak
            options.solver = MosekSolver()
            # options.solver = ClarabelSolver()

            result = gcs.SolveShortestPath(source, target, options)
            print(f"Status: {result.get_solution_result()}")

            # Creates Graph Viz of Relaxation
            # dot = gcs.GetGraphvizString(
            #     result=result, show_slacks=False, precision=2, scientific=True
            # )
            # Source(dot).render("gcs_graph_relax", format="svg", view=True)

            # Numerical instability for large cases n = {9, 11} may occur (rare)
            if not result.is_success():
                raise RuntimeError("Relxation failed due to numerical instability")
            
            success_count += 1
            
            relaxation = result.get_optimal_cost()
            details = result.get_solver_details()
            relax_time = details.optimizer_time # Mosek
            # relax_time = details.solve_time # Clarabel

            print(f"Relaxation: {relaxation:.5f} in {relax_time:.3f}s")

            options.max_rounded_paths = 5
            result = gcs.SolveShortestPath(source, target, options)
            print(result.get_solution_result())

            rounded = result.get_optimal_cost()

            details = result.get_solver_details()
            round_time = details.optimizer_time # Mosek
            # round_time = details.solve_time # Clarabel

            print(f"Rounding: {rounded:.5f} in {round_time:.3f}s")

            optimality = (rounded - relaxation) / relaxation * 100
            print(f"Optimality: {optimality:.5f}%")

            path = gcs.GetSolutionPath(source, target, result)
            total_solve_time = relax_time + round_time

            end_time = time.time()
            total_run_time = end_time - start_time

            # _, ax = plt.subplots()
            # plot_poly(ax, vrep, hrep, edges=False)

            # plot_path(ax, path, result)

            print(f"Total Run Time: {end_time - start_time:.3f}s")


            append_result_row(
                CSV_PATH,
                n=n,
                seed=SEED,
                num_vertices=gcs.num_vertices(),
                num_edges=gcs.num_edges(),
                formation_time=formation_time,
                relaxation_cost=relaxation,
                relaxation_time=relax_time,
                rounding_cost=rounded,
                rounding_time=round_time,
                optimality_gap=optimality,
                total_run_time=total_run_time,
            )

            plt.show()

            # Creates Graphviz of solution path
            # dot = gcs.GetGraphvizString(
            #     result=result, show_slacks=False, precision=2, scientific=False
            # )
            # Source(dot).render("gcs_graph", format="svg", view=True)
        
        except Exception as e:
            print(f"Failed (n={n}, seed={SEED}: {e})")

            with open(FAILED_PATH, "a") as f:
                f.write(f"{n},{SEED}\n")

            continue

tot_end = time.time()
print(f"\n\n\nDone in {tot_end - tot_start:.3f}s")