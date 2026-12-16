# 3D Vision Algorithms

Five projects on 3D reconstruction, point clouds and image analysis: dense stereo, structure from motion, point cloud registration, learned 3D descriptors, and change detection in satellite images. They began as coursework for 3D Data Processing at the University of Padova.

![Point clouds before and after ICP registration](docs/images/icp_registration.png)

*Point cloud registration: source (yellow) and target (blue) point clouds before and after ICP.*

## Projects

| Project | Topic | Built with | Result |
|---|---|---|---|
| [Stereo matching](stereo-matching-sgm/) | Dense disparity with Semi-Global Matching | C++, OpenCV | Disparity maps for three stereo pairs |
| [Structure from motion](structure-from-motion/) | Incremental 3D reconstruction from photos | C++, OpenCV, Ceres, Eigen | About 3,700 points from 9 images |
| [Point cloud registration](point-cloud-registration-icp/) | ICP with SVD and Levenberg-Marquardt solvers | C++, Open3D, Ceres, Eigen | RMSE 0.0034 on the bunny |
| [PointNet descriptors](pointnet-descriptors/) | Learning local 3D descriptors with a triplet loss | Python, PyTorch, Open3D | 58.3% keypoint matching accuracy |
| [Satellite change detection](satellite-change-detection/) | Finding changes between satellite images | C++, OpenCV | Recall 0.44, F1 0.12 on the LEVIR-CD test split |

## Repository structure

```
.
├── stereo-matching-sgm/
├── structure-from-motion/
├── point-cloud-registration-icp/
├── pointnet-descriptors/
├── satellite-change-detection/
└── docs/images/        # figures used in the READMEs
```

## Getting started

Each project builds on its own, and its README lists the dependencies and commands. Stereo matching and change detection need only a C++ compiler and OpenCV 4. The PointNet project is a notebook written for Google Colab.

The LEVIR-CD dataset used for change detection is not included because of its size. The [change detection README](satellite-change-detection/README.md#dataset) explains where to get it.

## Authors

**Mohammad Pezeshki**

Structure from motion was done together with **[Fatemeh Azad](https://github.com/fatemeh-azad)**.

The first four projects build on starter code from the course. Each README says which parts were implemented here.
