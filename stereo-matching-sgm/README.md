# Stereo Matching with Semi-Global Matching

Computes a dense disparity map from a rectified stereo pair using Semi-Global Matching (SGM) with a census transform matching cost.

![Right image, ground truth and SGM output for three scenes](../docs/images/stereo_disparity.png)

## How it works

1. **Matching cost.** Each image is census-transformed over a 3×3 window. The cost of a disparity is the Hamming distance between census codes, summed over a 3×3 window.
2. **Path costs.** Costs are accumulated along 8 directions. A small penalty (P1 = 3) applies to disparity changes of one, and a larger one (P2 = 40) to bigger jumps.
3. **Aggregation.** The 8 path costs are summed for every pixel and disparity.
4. **Disparity selection.** Each pixel takes the disparity with the lowest total cost.

The parts implemented here are path cost computation (`compute_path_cost`) and aggregation (`aggregation`), both in [sgm.cpp](sgm.cpp). The rest is course starter code.

## Build

Requires a C++11 compiler, OpenCV 4 and `pkg-config`. On Debian or Ubuntu:

```bash
sudo apt install build-essential pkg-config libopencv-dev
make
```

## Run

```bash
./sgm <right image> <left image> <right ground truth> <output image> <disparity range>
```

For example:

```bash
./sgm Examples/Aloe/right.png Examples/Aloe/left.png Examples/Aloe/rightGT.png aloe.png 85
```

## Results

Mean squared error against the ground truth, as printed by the program with a disparity range of 85:

| Scene | MSE |
|---|---|
| Aloe | 128.2 |
| Cones | 476.4 |
| Rocks1 | 558.9 |

The largest errors are along the right border, where the matching pixels fall outside the other image, and around occluded object edges. There is no left-right consistency check or other post-processing.

Saved disparity maps are in [results/](results/).

## Reference

H. Hirschmüller, "Stereo Processing by Semiglobal Matching and Mutual Information", *IEEE TPAMI*, 2008.
