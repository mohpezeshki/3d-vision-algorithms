# Change Detection in Satellite Images

Finds what changed between two satellite images of the same place taken at different times, and outputs a binary change mask. It uses only classical computer vision in C++ and OpenCV, with no deep learning.

![Before, after, ground truth and prediction for two test tiles](../docs/images/change_detection.png)

*The best and the median test tile by IoU, among tiles that contain changes.*

## How it works

```mermaid
flowchart LR
    A[Before and after images] --> B[Contrast normalisation<br/>CLAHE]
    B --> C[Registration<br/>ORB + RANSAC homography]
    C --> D[Absolute difference<br/>+ Gaussian blur]
    D --> E[Otsu threshold]
    E --> F[Morphological<br/>open and close]
    F --> G[Change mask]
```

1. **Normalisation.** CLAHE on the lightness channel reduces lighting differences between the two dates.
2. **Registration.** Up to 4,000 ORB features are detected along image edges and matched in both directions with a ratio test of 0.72. A RANSAC homography then warps the after image onto the before image. With fewer than 25 inliers an affine model is used instead, and with fewer than 10 the image is left unwarped.
3. **Change detection.** The absolute greyscale difference is blurred and thresholded with Otsu's method.
4. **Clean-up.** A 3×3 opening removes specks and a 5×5 closing fills small gaps.
5. **Evaluation.** The mask is compared with the ground truth pixel by pixel.

| Source file | Role |
|---|---|
| [main.cpp](src/main.cpp) | Loads the dataset, runs the pipeline, averages the metrics |
| [feature_matching.cpp](src/feature_matching.cpp) | ORB matching and homography estimation |
| [change_detection.cpp](src/change_detection.cpp) | Builds the change mask |
| [image_utils.cpp](src/image_utils.cpp) | Image I/O, CLAHE, thresholding, morphology |
| [evaluation.cpp](src/evaluation.cpp) | IoU, precision, recall and F1 |

## Dataset

The project uses [LEVIR-CD](https://www.kaggle.com/datasets/mdrifaturrahman33/levir-cd), a set of 1024×1024 image pairs labelled for building changes. Download it and arrange it like this:

```
satellite-change-detection/
└── data/LEVIR/
    ├── train/
    ├── val/
    └── test/
        ├── A/        # before images
        ├── B/        # after images
        └── label/    # ground truth masks
```

## Build and run

Requires CMake 3.12 or newer, a C++17 compiler and OpenCV 4. On Debian or Ubuntu:

```bash
sudo apt install build-essential cmake libopencv-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
cd build && ./change_detection
```

Run it from `build/`, because the data and output paths are relative. It processes the test split. To use another one, change `dataset_root` in [main.cpp](src/main.cpp) and rebuild.

For each pair, `output/` receives `<name>_pred.png`, the change mask, and `<name>_overlay.png`, the detected changes outlined in red on the before image.

## Results

Metrics are averaged over all image pairs in each split:

| Split | Pairs | IoU | Precision | Recall | F1 |
|---|---|---|---|---|---|
| Train | 445 | 0.057 | 0.068 | 0.426 | 0.104 |
| Validation | 64 | 0.059 | 0.068 | 0.448 | 0.106 |
| **Test** | **128** | **0.066** | **0.078** | **0.442** | **0.118** |

These come from re-running the code. The test row in the [report](docs/report.pdf) repeats the training figures by mistake, so use the table above.

### Why precision is low

The method finds about 44% of the changed pixels, but most of what it marks is not a labelled change. LEVIR-CD labels only buildings, while image differencing responds to any visible change, including vegetation, bare soil, roads, shadows and season. Otsu's threshold also always splits the image in two, so it marks regions even where nothing changed.

### Possible improvements

- Compare structure or texture as well as brightness, for example with SSIM or gradients.
- Filter regions by size and shape to favour buildings.
- Mask out vegetation using colour.
- Use a learned model, which can tell buildings from other changes.

## Documents

- [Project report](docs/report.pdf)
- [Project proposal](docs/proposal.pdf)

## Author

Mohammad Pezeshki
