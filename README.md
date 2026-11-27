# Space Filling Forest Star for Dubins vehicles and polynomial trajectories

The library provides SFF, NR-SFF\*, SFF\*, sPRM, PRM\*, RRT, RRT\*, Multi-T-RRT and Lazy TSP planners. It supports Euclidean planning, the Dubins car and airplane models, and polynomial trajectories in 2D and 3D. RRT\* supports single-goal problems; SFF\* also supports multi-goal Dubins tours.

This is a standalone C++17 program built with Make. Run the commands below from the repository root, for example:

```bash
cd ~/dev_ws/src/dubins_space_filling_forest
```

`COLCON_IGNORE` keeps this project and its GDIP dependency out of ROS 2 package discovery when the checkout is inside a colcon workspace. Build it with Make using the steps below.

## Dependencies on Ubuntu 24.04

```bash
sudo apt update
sudo apt install build-essential cmake git curl \
  libgmp-dev libflann-dev liblz4-dev libyaml-cpp-dev
```

- **Compiler:** C++17 support is required. The default is `g++`; GCC 8 is not required. Select another compiler with a `CXX` override, for example `make CXX=g++-13`.
- **GMP, FLANN, LZ4, YAML-CPP:** the Makefile uses the system development packages above. The FLANN and YAML-CPP submodules do not need to be initialized or built.
- **GDIP and RapidQuadrocopterTrajectories:** initialize the pinned forks below. GDIP includes the project's Dubins airplane implementation. The trajectory library is required even for Dubins-only runs because the executable includes the polynomial planners.
- **RAPID 2.01:** provide its sources separately as described below. Retain their license notices, which permit educational, research and nonprofit use.
- **TSP solver:** LKH or Concorde is needed to compute multi-goal tours. Single-goal planning works without a TSP solver.

### Initialize the required submodules

For an existing checkout or a fresh clone:

```bash
git submodule update --init --recursive -- lib/gdip lib/RapidQuadrocopterTrajectories
```

Use these pinned forks. The build compiles GDIP's `core` CMake project directly, without downloading GoogleTest or building its examples and language wrappers.

The custom `flann::L2Dubins` functor is supplied in `src/flann-dubins.h`. It was recovered verbatim, with its BSD license notice, from this repository's original bundled FLANN copy in commit `b709cfa`. No edits to system FLANN headers are needed.

### Provide RAPID sources

Place the RAPID files directly in **`lib/rapid-2.01`** (the previously documented `rapid-2.0.1` spelling was incorrect). Copy the `*.C` and `*.H` files from another local RAPID installation, or download this pinned [RAPID 2.01 source copy](https://github.com/vistalab/dwi-tools-source/tree/1c35565358271662a520cd69d7d1511d02339437/RAPID201):

```bash
(
  set -e
  mkdir -p lib/rapid-2.01
  rapid_url="https://raw.githubusercontent.com/vistalab/dwi-tools-source/1c35565358271662a520cd69d7d1511d02339437/RAPID201"
  for file in RAPID.C build.C collide.C overlap.C \
              RAPID.H RAPID_private.H RAPID_version.H \
              matvec.H moments.H obb.H overlap.H; do
    curl -fsSL --retry 3 "$rapid_url/$file" -o "lib/rapid-2.01/$file"
  done
)
```

Keep the license notices embedded in these files. The Makefile compiles the legacy sources with C++98 and creates `libRAPID.a`; RAPID's original Makefile is not needed.

## Build

```bash
make -j2 install
```

This builds RAPID, GDIP's core library and the trajectory generator before compiling `release/main`. Everything is installed into the checkout; `sudo` is unnecessary. Repeating the command is supported. `make` also builds the release executable and any missing local libraries.

For the debugging executable, `debug/main`:

```bash
make -j2 debug
```

Start with two parallel jobs: template-heavy compilation can use substantial memory. Use the same compiler for dependencies, release and debug builds. When switching toolchains, rebuild the dependency libraries too; `make clean` removes only the planner's objects and executables.

Generated libraries, objects, executables and planning results stay in ignored locations. Dependency submodules may show untracked build artifacts in `git status`; do not commit those artifacts.

## Configure a TSP solver

The supplied configurations default to `solver/lkh/LKH-3.0.6/LKH`. This is a compatibility location, not a requirement to use version 3.0.6. Obtain and build LKH using the [author's instructions](https://webhotel4.ruc.dk/~keld/research/LKH-3/), or reuse an existing executable.

For this workspace, the verified executable is `../../LKH-2.0.10/LKH-2`. To make it available at the default location:

```bash
(
  set -e
  lkh_binary="$(realpath ../../LKH-2.0.10/LKH-2)"
  test -x "$lkh_binary"
  mkdir -p solver/lkh/LKH-3.0.6
  test -e solver/lkh/LKH-3.0.6/LKH || \
    ln -s "$lkh_binary" solver/lkh/LKH-3.0.6/LKH
)
```

Replace the binary path for a different installation. Alternatively, set a **repository-relative executable path** in your YAML:

```yaml
TSP-solver:
  type: LKH
  path: ../../LKH-2.0.10/LKH-2
```

The wrapper prepends the current working directory to this path. The existing `../LKH-3.0.13/LKH-3` binary in this workspace returned a tour whose cost did not match the input matrix during validation; this installation therefore uses LKH 2.0.10. This observation concerns that local binary, not all LKH 3 installations.

The legacy `make lkh` helper downloads LKH 3.0.6 from an old HTTP URL; it is unnecessary with an existing solver. Concorde is optional. Its bundled installer expects **CPLEX**, configured through `CPLEX_ROOT_DIR` in the Makefile or on the `make concorde` command line. CGAL does not satisfy that installer. Concorde/CPLEX was not installed or tested here.

## Run

Always run from the repository root: model, obstacle, solver and output paths are resolved against the working directory. Create output directories first; the program does not create directories for saved results.

```bash
mkdir -p output/sff_smoke
./release/main tests_2D/test_sff_smoke.yaml
```

This free-space example uses **Dubins SFF\*** (`solver: sff`, `optimize: true`) to visit three cities with two candidate headings per city. It has a 5,000-iteration limit and a small turning radius relative to its sampling distance, to keep the installation check quick. It exercises both the planner and LKH.

Results are written to:

- `output/sff_smoke/goals.tri`: city positions.
- `output/sff_smoke/tour.tri`: sampled tour segments; a successful tour contains data beyond the header.
- `output/sff_smoke/params.csv`: one appended, headerless row per run. Column 4 is `solved`/`unsolved`; column 7 is the tour length and should be finite. Column 6 is `[NaN]` for multi-goal Dubins problems because their heading-dependent distance matrix is not exported in that column.

General invocation:

```bash
./release/main configuration-file.yaml [iteration-id]
```

`iteration-id` defaults to 0. A nonzero value adds a suffix to saved geometry filenames and is recorded in the shared parameters CSV; it is not a random seed. Planning uses random sampling, so path lengths vary. Exit status 0 alone does not establish that a problem was solved: inspect the parameters and tour output.

The supplied examples are in `tests_2D/`, `tests_3D/`, `tests_2DPolynom/` and `tests_3DPolynom/`. In particular, `tests_2D/test_2D.yaml` selects RRT\*, not SFF\*:

```bash
mkdir -p output
./release/main tests_2D/test_2D.yaml
```

That single-goal example disables its configured TSP solver and includes unnecessary TSP output requests. Omit `TSP-solver`, `save.TSP-file` and `save.TSP-paths` in your own single-goal configurations to avoid those messages. Dubins TSPLIB file export (`save.TSP-file`) is unimplemented and reports `Saving DTSP file is not supported`; the single-goal roadmap is still saved.

## YAML configuration reference

The previously mentioned `config-file_manual.pdf` is absent from this checkout. Start with the smoke example and these keys; parsing is implemented in `src/main.cpp`.

| Key | Meaning |
| --- | --- |
| `problem.solver` | `sff`, `rrt`, `prm`, `lazy-tsp`/`lazy-rrt`, or `lazy-sff`. |
| `problem.optimize` | Selects the optimizing variant; use `true` with `sff` for SFF\*. |
| `problem.dimension` | `2D`, `2DDubins`, `3D`, `3DDubins`, `2DPolynom`, or `3DPolynom`. |
| `problem.iterations` | Maximum planner iterations. |
| `robot` | Required model `{path: ..., type: obj}`; the supplied robot is `./models/robot_small.obj`. |
| `obstacles` | Optional list of `{path: ..., type: obj/map, position: ...}` objects. |
| `cities` | Required list of states. Multi-goal planning uses multiple entries with no `goal`. The experimental `acities` key in some examples is ignored. |
| `goal` | Single destination state. Specifying it disables TSP computation. |
| `range` | Use `autodetect: true` with an obstacle map, or explicit quoted `x`, `y`, and, for 3D, `z` intervals such as `'[-5; 15]'`. Free space requires explicit bounds. `3DDubins` also accepts a symmetric `pitch` interval. |
| `distances` | Required `collision`, `sampling`, and `tree` distances. |
| `algorithm` | Dubins problems require `dubins-radius` and `dubins-resolution`. Multi-goal heading resolution must be even and at least 2. `m2r-ratio` scales lengths; angles stay in radians. `bias` and `misses` control exploration. |
| `TSP-solver` | Optional `{type: LKH/Concorde, path: ...}` for tours; required for Lazy TSP. |
| `save` | Optional `goals`, `params`, `tree`, `roadmap`, and `TSP-paths` entries. Each has a `path`; geometry entries accept `type: map/obj`. Create parent directories first. |
| `dynamics` | Required for polynomial trajectories; use the corresponding `tests_*Polynom/` examples. |

States are quoted, semicolon-separated strings, with angles in radians:

| Dimension | State format |
| --- | --- |
| `2D` | `'[x; y]'` |
| `2DDubins` | `'[x; y; heading]'` |
| `3D` | `'[x; y; z; yaw; pitch; roll]'` |
| `3DDubins` | `'[x; y; z; yaw; pitch]'` |
| `2DPolynom` | `'[x; y; vx; vy; ax; ay]'` |
| `3DPolynom` | `'[x; y; z; vx; vy; vz; ax; ay; az]'` |

## Validated setup

Release and debug builds were checked on Ubuntu 24.04 with GCC 13.3.0, CMake 3.28.3, system FLANN 1.9.2 and YAML-CPP 0.8.0. Validation covers repeated installation, multi-goal Dubins SFF\* with LKH 2.0.10, the supplied single-goal Dubins example, and CLI errors (status 2 without arguments, status 1 for a missing configuration). GDIP emits deprecation warnings for `std::random_shuffle`; these do not prevent these GCC builds. The 3D and polynomial planners are compiled into the executable but were not exercised by these runtime checks.

## Run the `geofence_v3` mission (SFF* only)

The mission runner imports the existing mission and its saved GCC preprocessing.
It **does not execute the obstacle-aware DTSP planner** or modify its inputs or
saved results.

**Current full-mission result:** no validated tour has been obtained within the
tested resource/settings limits. The 83-city, 10-heading runs exhausted the 4 GiB
address-space limit. A four-heading diagnostic pilot completed optimization but
was rejected because LKH selected an unavailable transition or depot-heading
state. Generated PNGs from these attempts are explicitly labeled diagnostics;
they are not successful tours. The smaller native regression missions validate.
These results are native planner limitations to resolve before comparing tour
quality or performance with DTSP, rather than input-conversion failures.

Run from this checkout:

```bash
make -j2 install
python3 tools/run_mission.py --show
```

The default mission is the neighboring
`../motion_planning/dtsp_obstacle_vg/mission_data/sim/geofence_v3` directory. An
explicit location can be selected with `--mission-dir /path/to/geofence_v3`.
Without `--show`, the plot is saved without opening a GUI. To prepare and inspect
the generated files without running either solver:

```bash
python3 tools/run_mission.py --prepare-only
```

Conversion and independent validation require the existing Julia environment's
`LibGEOS`, `GeoInterface`, `YAML`, and `Dubins` packages (the existing collision
helper also imports `Plots`). Python uses `PyYAML`, NumPy and Matplotlib. These
are the environments already used by the neighboring DTSP project. The runner
does not install packages or activate/change that project's environment.

### What is imported

- The 99 raw waypoints are checked against the cached inputs. The saved GCC
  preprocessing removes 7 targets and clusters the remaining 92 into **82
  required targets**. The depot makes **83 cities**. Additional visibility-graph
  detour points from old DTSP solutions are not imported as required targets.
- The depot and initial yaw come from `scenario_meta.yaml`: approximately
  `[-12.28855; -15.57261; 0]`. The stale `scenario_id: geofence_v0` in that file
  is recorded as source metadata; the directory name identifies this run.
- The robot is modeled conservatively through the existing approximately
  **0.921954 m** obstacle inflation and inward geofence buffer, derived from its
  1.4 m by 1.2 m footprint. The larger approximately 1.843909 m waypoint exclusion
  is used to verify the original target filtering, not to inflate path obstacles
  a second time.
- The exterior of the concave safe geofence is forbidden. GEOS constrained
  triangulation creates a native SFF* map and verifies its geometric union;
  using only rectangular sampling limits would allow leaving the mission.
- RAPID uses a nondegenerate triangle with 1 micrometre coordinate extent around
  the robot center against this already buffered map. A zero-area point triangle
  does not reliably collide in RAPID. The numerical proxy adds a tiny
  conservative margin; the original robot mesh would double-count clearance.

The generated configuration uses `2DDubins`, SFF*, radius 2 m, 10 headings, scale
1, 0.05 m sampling for collision checks/output, 3 m expansion, 6 m tree connection,
0.95 exploration bias, 100,000 iterations and seed 1. Ten headings satisfy SFF*'s
even-heading requirement; the historical GCC run used nine. This is an SFF* run,
not a matched performance comparison with those historical results.

Two optional native settings support this workflow:

```yaml
problem:
  seed: 1
  fix-start-heading: true
```

`seed` accepts an unsigned 64-bit integer and seeds planner/FLANN randomness.
Without it, the original time-based planner seed remains. `fix-start-heading`
requires multi-goal `2DDubins` and a TSP solver; it locks the first city's
arrival/departure to that city's specified yaw and rotates the saved tour to
start at that depot. Without it, the original free-heading behavior remains.

### Outputs and validity

Each invocation creates a fresh `output/geofence_v3/run_<timestamp>/` directory:

| File | Contents |
| --- | --- |
| `mission.yaml`, `map.tri`, `proxy.obj` | Generated native SFF* inputs. |
| `geometry.yaml` | Target states, full buffered geometry, source/cache hashes and settings. |
| `sff.log`, `prepare.log`, `validate.log` | Conversion, native solver and independent validation logs. |
| `goals.tri`, `tour.tri`, `params.csv` | Native SFF* results. |
| `validation.yaml`, `run-summary.yaml` | Coverage, closure/heading, collision checks, process status and wall time. |
| `tour.png` | Native SFF* plotter overlay with equal XY scaling and depot/geofence markers. |

The runner uses `tools/plotting.py` on the actual exported SFF* path. It does not
replace forest detours with direct city-to-city Dubins connections. Reconstruction
also preserves headings when reversing sampled edges and includes connector/end
poses, so plotting and validation see the same forward trajectory.

The native process group has a default 600-second timeout; native processes and
LKH inherit a 4 GiB address-space limit per process. `--timeout`, `--memory-gib`,
`--iterations`, `--headings` (even, at least 2), and `--seed` override those settings.
`--output-dir` must be new or empty to prevent mixing results. A timeout, allocation
failure, incomplete tour, or validation failure is recorded with a nonzero runner
exit status. Failed runs may still have a diagnostic map/path PNG; its title does
not label it a valid tour. The runner never silently removes targets or relaxes
constraints to obtain a successful result.

Recorded pilot attempts on this workspace (all retain 82 targets plus depot,
the 2 m turning radius and the original clearance geometry):

| Output directory below `output/geofence_v3/` | Headings | Iterations | Native time | Result |
| --- | ---: | ---: | ---: | --- |
| `pilot_seed1/` | 10 | 100000 | 113.3 s | 4 GiB allocation limit |
| `pilot_seed1_20000/` | 10 | 20000 | 446.1 s | 4 GiB allocation limit |
| `pilot_seed1_h4_corrected/` | 4 | 20000 | 291.9 s | Unavailable transition/depot heading; no tour exported |

The four-heading pilot can be reproduced with
`python3 tools/run_mission.py --headings 4 --iterations 20000`. It is a coarser
search than the default ten headings, not a matched comparison against the saved
nine-heading GCC run. An earlier four-heading process was stopped and marked
`superseded` after a direct-root reversed-heading defect was confirmed; the
`h4_corrected` attempt uses the corrected build. Native code also checks reversed
root headings, sampled endpoints and the tiny RAPID collision proxy in regression
tests. No native path-storage or heading-expansion algorithm was replaced to make
this mission appear successful.

### Mission-runner regression checks

```bash
python3 -m unittest discover -s tests -p test_native_options.py -v
python3 tests_2D/test_mission_runner.py
julia --startup-file=no tests_2D/test_mission_preparation.jl
julia --startup-file=no tests/test_mission_validation.jl
```

The native tests cover fixed depot yaw, seeded repeatability, legacy configuration
compatibility and invalid TSP output. Geometry tests cover concavity/holes and
cache mismatches. Validation tests include a curved-path collision that a straight
chord test misses. Runner tests cover bounded execution, invalid/nonfinite limits,
and protection against overwriting existing results. Runner invocations serialize
native execution because the upstream TSP wrapper uses shared temporary filenames.
