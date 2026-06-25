# Bundle Adjustment

Given several cameras with noisy calibrations and a set of noisy 3D points, plus
exact 2D observations of those points, recover the camera calibrations
(extrinsics + focal length) and the 3D point positions so that every point
reprojects onto its observed pixel. Because the data is synthetic, a correct
solution drives the reprojection error to ~0.

The project ships **two solvers behind one interface**:

- a **hand-written Levenberg-Marquardt** solver (analytic Jacobian, on-manifold
  rotation update, normal equations solved with Eigen), and
- a **Ceres** solver (autodiff reprojection cost, sparse Schur),

so the same problem can be solved either way and the results compared.

## Layout

```
include/ba/      public API, one header per concern
  types.hpp        Camera, Observation, Scene (Eigen-backed)
  camera.hpp       projection, Rodrigues, reprojection error
  jacobian.hpp     analytic residual + Jacobian
  triangulate.hpp  DLT triangulation
  robust.hpp       Huber weighting + outlier injection
  solver.hpp       BundleAdjuster interface + makeSolver factory
src/             implementations (json.hpp is a private I/O detail)
  solver_handwritten.cpp   Levenberg-Marquardt with Eigen
  solver_ceres.cpp         Ceres problem + cost functor
apps/ba_main.cpp command-line application
tests/           GoogleTest unit tests (projection, Jacobian, solver)
viewer/view.py   optional Open3D viewer
Dockerfile       reproducible multi-stage build
```

## Dependencies

Eigen, Ceres, and GoogleTest. Install locally with Homebrew:

```
brew install cmake eigen ceres-solver googletest
```

…or skip local setup entirely and use Docker (below).

## Build and test (local)

```
cmake -S . -B build -G Ninja          # configure (-DBA_WITH_CERES=OFF to skip Ceres)
cmake --build build                   # build the library, app, and tests
ctest --test-dir build --output-on-failure
```

## Run

```
./build/ba_main data/noisy-calibrations-and-world-points.json                    # hand-written solver
./build/ba_main data/noisy-calibrations-and-world-points.json --solver ceres     # Ceres solver
./build/ba_main data/noisy-calibrations-and-world-points.json --triangulate      # rebuild 3D points by triangulation first
./build/ba_main data/noisy-calibrations-and-world-points.json --robust           # outlier experiment (plain vs Huber)
./build/ba_main data/noisy-calibrations-and-world-points.json --check-jacobian   # analytic vs finite-difference check
```

Output is written to `answer.json` (override with `--out`).

## Build and run with Docker (no local toolchain needed)

```
docker build -t ba .
docker run --rm -v "$PWD:/work" -w /work ba data/noisy-calibrations-and-world-points.json --solver ceres
```

The image build also runs the test suite, so a broken build or a failing test
fails `docker build`.

## Visualize (optional)

```
cd viewer && uv venv && uv pip install -r requirements.txt
# the program writes scene.ply; then:
.venv/bin/python view.py
```

See `NOTES.md` for the maths, the design decisions, and the references.
