# Notes

## Problem

N cameras and M 3D points. Each camera has a noisy calibration (rotation,
translation, focal length) and we have a noisy initial guess for every 3D point,
plus exact 2D observations. Recover the calibrations and points so each point
reprojects onto its observed pixel. The data is synthetic, so the optimum drives
the reprojection error to ~0.

## Camera model

OpenCV pinhole. For a world point `X` and camera `(R, t, f, cx, cy)`:

```
Xc = R*X + t           u = f*Xc/Zc + cx           v = f*Yc/Zc + cy
```

Only the focal length is unknown among the intrinsics (`cx, cy` are given and the
aspect ratio is 1, so a single `f`). Verified on `projection-check.json`:
reprojection error 0.0000 px.

## Unknowns

Per camera: 3 rotation + 3 translation + 1 focal = 7. Per point: 3. For the main
file that is `7*13 + 3*204 = 703` unknowns. Counts and ids are read from the
file; nothing is hardcoded.

## Two solvers behind one interface

`BundleAdjuster` (see `include/ba/solver.hpp`) is an abstract interface; the
application picks an implementation by name at runtime. This keeps the two very
different optimizers swappable and directly comparable.

**Hand-written Levenberg-Marquardt** (`solver_handwritten.cpp`). Each iteration
builds the normal equations `H = JᵀWJ` and `g = JᵀWr` from an analytic 2x7
(camera) and 2x3 (point) Jacobian per observation, adds LM damping to the
diagonal, and solves with Eigen's `ldlt`. Rotations are updated on the manifold:
solve for a small 3-vector, map it to a rotation with Rodrigues, and
right-multiply it onto the current matrix (`R <- R * Exp(δ)`), so the matrix
stays a valid rotation and the 3 unknowns match the 3 true degrees of freedom.
The analytic Jacobian is checked against finite differences in the tests.

**Ceres** (`solver_ceres.cpp`). The same residual is written once as an autodiff
cost functor; Ceres differentiates it, builds the problem, and solves it with a
sparse Schur step. This is how the problem would be solved in production, and it
serves as an independent cross-check of the hand-written result.

Both reach mean reprojection error ~0 (independently re-verified by reprojecting
the written `answer.json`).

**Gauge freedom.** The whole scene can be rotated, translated, or rescaled
without changing any pixel, so the absolute frame is unobservable (a 7-DOF
ambiguity). LM damping keeps the system solvable, and because reprojection error
is gauge-invariant the saved answer is still correct. It is also why the error
can reach exactly 0 without the absolute poses being uniquely pinned down.

## Extensions

- **Triangulation init** (`--triangulate`): ignore the given 3D points and
  rebuild every one from the observations with linear (DLT) triangulation, then
  bundle-adjust. Still reaches 0 px, showing the 3D points are not needed.
- **Robustness** (`--robust`): corrupt ~10% of observations with large offsets,
  then solve with plain least squares vs a Huber loss. Plain lets the inlier
  error drift to ~3.5 px; Huber holds it at ~0.3 px and leaves the outliers with
  large residuals (correctly ignored).
- **Visualization**: the program writes `scene.ply` (input vs optimized scene,
  with correction lines); `viewer/view.py` opens it in Open3D.

## Engineering / build

- **CMake** with separate library, application, and test targets, so the build
  scales beyond a single file. Feature switches (`BA_WITH_CERES`,
  `BA_BUILD_TESTS`) make optional dependencies opt-in.
- **Eigen** for all linear algebra (matrices, blocks, the dense solve).
- **GoogleTest** + `ctest` for unit tests (projection, Jacobian vs finite
  differences, solver convergence), replacing an ad-hoc check mode.
- **Docker** (multi-stage) for a build that needs only Docker on the reviewer's
  machine; the image build runs the tests, so a failing test fails the build.
- A small public-header / private-source split; JSON parsing is an internal
  detail (`src/json.hpp`), not part of the API.

## Results

Main file (13 cameras, 204 points, 2016 observations), starting mean error
122.86 px:

| route | final mean / max |
|---|---|
| hand-written, given 3D points | 0.000000 / 0.000000 px |
| Ceres, given 3D points        | 0.000000 / 0.000000 px |
| hand-written, triangulated points | 0.000000 / 0.000000 px |

## Use of AI

I used AI (Claude) and web search to research the methods and to help with the
restructuring into a CMake/Eigen/Ceres/Docker project, and to draft parts of the
code and these notes. I designed the structure, chose the approach, and reviewed
and ran everything myself; the tests and the independent reprojection checks are
the evidence I relied on rather than taking any output on trust.

## References

1. B. Triggs, P. McLauchlan, R. Hartley, A. Fitzgibbon, "Bundle Adjustment - A
   Modern Synthesis," Vision Algorithms: Theory and Practice, LNCS 1883,
   Springer, 2000, pp. 298-372.
2. M. I. A. Lourakis, A. A. Argyros, "SBA: A Software Package for Generic Sparse
   Bundle Adjustment," ACM TOMS 36(1), 2009, pp. 1-30.
3. R. I. Hartley, P. Sturm, "Triangulation," Computer Vision and Image
   Understanding, 68(2), 1997, pp. 146-157.
