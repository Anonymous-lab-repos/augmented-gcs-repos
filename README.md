# augmented-gcs-anonymous
Motion planning with precedence specifications via augmented **graphs of convex sets (GCS)**.

## 📦 Installation
```
git clone https://github.com/Anonymous-lab-repos/augmented-gcs-repos.git
cd augmented-gcs-anonymous
pip install -r requirements.txt
```

## 🔗 Dependencies
- Required:
  - [Python](https://www.python.org) 3.12+
  - [Drake](https://drake.mit.edu) (>=1.44.0)
- Optional:
  - [MOSEK](https://www.mosek.com) (license only)
  - [Graphviz](https://graphviz.org)

All other packages are either bundled with Drake or listed in `requirements.txt`.

### Notes:
- Drake now supports [Clarabel](https://clarabel.org/stable/), an open-source
solver for convex optimization problems, which can also be used to solve a
shortest path problem on augmented GCS. 
  - Performance of Clarabel on augmented GCS is very close to Mosek.
  - If you don't have a Mosek license, Clarabel will be used automatically, 
  with no extra installation.
- Graphviz is only used for visualizing augmented GCS, if not installed, comment
out `utils.plot_layers()` in examples scripts.

## ▶️ Usage
- Run `2keys2doors.py` to produce solution of following environment.
<img src="docs/2keys2doors.png" alt="Overview diagram" width="400">

- Run `5keys5doors.py` to produce solution of following environment.
<img src="docs/5keys5doors.png" alt="Overview diagram" width="400">

- Run `benchmark_experiments.py` to generate a random maze puzzle with customized parameters.
<img src="docs/maze_solution.png" alt="Overview diagram" width="300">
