# Structure from Motion

Reconstructs a sparse, coloured 3D point cloud and the camera poses from a set of overlapping photos taken with a calibrated camera.

![Feature matches between image pairs](../docs/images/sfm_matches.jpg)

*Geometrically verified ORB matches on the two provided datasets.*

![Reconstructed point clouds](../docs/images/sfm_clouds.png)

*The resulting point clouds. The most distant 5% of points are hidden for readability.*

## How it works

The pipeline is split into two programs.

**`matcher`** finds correspondences between images:

1. Undistort each image and extract up to 10,000 ORB features with their colours.
2. Match every image pair by brute force with cross-checking.
3. Fit an essential matrix and a homography with RANSAC, and keep the inliers of whichever model explains more matches.

**`basic_sfm`** reconstructs the scene incrementally:

1. Choose a seed pair where the essential matrix has more inliers than the homography and the camera moves mostly sideways.
2. Register further cameras one at a time and triangulate new points, keeping only those in front of both cameras.
3. After each step, refine poses and points with bundle adjustment in Ceres, using a Cauchy loss to limit the effect of outliers.

The parts implemented here are feature extraction, matching, seed pair selection, triangulation, the reprojection error and the bundle adjustment residuals. These are in [features_matcher.cpp](src/features_matcher.cpp) and [basic_sfm.cpp](src/basic_sfm.cpp). The surrounding framework is course starter code.

## Build

Requires CMake, OpenCV 4 with the `xfeatures2d` contrib module, Ceres Solver, Eigen 3 and Boost Filesystem. On Debian or Ubuntu:

```bash
sudo apt install build-essential cmake libopencv-dev libceres-dev libeigen3-dev libboost-filesystem-dev
cmake -S . -B build
cmake --build build
```

With CMake 4 or newer, add `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` to the first `cmake` command.

## Run

```bash
./bin/matcher <calibration file> <image folder> <output data file> [focal length scale]
./bin/basic_sfm <data file> <output PLY file>
```

For the provided datasets, use a focal length scale of 1.1:

```bash
./bin/matcher datasets/3dp_cam.yml datasets/images_1 data1.txt 1.1
./bin/basic_sfm data1.txt cloud1.ply
```

When matching finishes, `matcher` shows the matches in a window. Press any key for the next pair or Esc to quit. The PLY files open in MeshLab.

## Results

| Dataset | Images | Reconstructed points |
|---|---|---|
| `images_1` (toys) | 9 | 3,680 |
| `images_2` (plant) | 15 | 3,789 |
| `our_images` (mug, our own photos) | 19 | 30 |

The reconstruction works on both provided datasets but fails on our own photos of a mug, where only 30 points survive. The camera for that dataset was calibrated with a checkerboard, and the result is in `datasets/3dp_cam_1.yml`.

Point clouds and match files are in [results/](results/). In the PLY files, pure green points mark camera positions. The [report](docs/report.pdf) has more detail.

## Authors

Mohammad Pezeshki and [Fatemeh Azad](https://github.com/fatemeh-azad). Task 1 (features) was shared, Mohammad worked on matching and triangulation, and Fatemeh worked on seed selection, the cost function and bundle adjustment.
