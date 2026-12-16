# Point Cloud Registration with ICP

Aligns two point clouds with the Iterative Closest Point (ICP) algorithm. The rigid transformation at each step can be computed in closed form with SVD or by Levenberg-Marquardt optimisation, so the two can be compared.

![Point clouds before and after registration](../docs/images/icp_registration.png)

*Source (yellow) and target (blue) before and after registration.*

## How it works

Each ICP iteration:

1. Finds the nearest target point for every source point with a KD-tree, and drops pairs that are too far apart.
2. Estimates the rigid transformation between the matched points:
   - **`svd`**: centre both sets, decompose their covariance matrix, and correct for reflections.
   - **`lm`**: minimise point-to-point distances with Ceres, using an axis-angle rotation and automatic differentiation.
3. Applies the transformation only if it lowers the RMSE.

The program runs 100 iterations. The parts implemented here are the correspondence search, both solvers and the main loop, all in [Registration.cpp](src/Registration.cpp).

## Build

Requires CMake 3.20 or newer, the [Open3D C++ library](https://www.open3d.org/docs/release/cpp_api.html), Ceres Solver and Eigen 3.

```bash
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/open3d_install
cmake --build build
```

## Run

```bash
./build/registration <source cloud> <target cloud> <svd|lm>
```

For example:

```bash
./build/registration data/bunny/source.ply data/bunny/target.ply svd
```

A viewer opens with the clouds before registration. Close it to start ICP, and a second one shows the result. The program prints the RMSE and writes `merged_registered_cloud.ply` and `transformation.txt` to the current directory.

## Results

| Model | RMSE (SVD) | RMSE (LM) |
|---|---|---|
| Bunny | 0.003420 | 0.003420 |
| Dragon | 0.005640 | 0.005640 |
| Vase | 0.016218 | 0.016220 |

Both solvers reach practically the same alignment. The vase is a noisier scan, which explains its higher error.

Merged clouds are in [results/](results/), and the [report](docs/report.pdf) has more detail.

## Known limitation

`transformation.txt` holds only the last accepted ICP increment, not the full source-to-target transformation. Use the merged cloud to inspect the alignment.
