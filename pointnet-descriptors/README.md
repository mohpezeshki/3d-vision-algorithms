# Point Cloud Descriptors with TinyPointNet

Trains a small PointNet-style network to describe the local shape around a 3D point, then uses the descriptors to match keypoints between a clean and a noisy version of a model.

![Training and validation loss](../docs/images/pointnet_loss.png)

## How it works

**Training data.** Each sample is a triplet of neighbourhoods with a radius of 0.02:

- **Anchor**: around a random point on the model.
- **Positive**: around the matching point in a noisy copy, randomly rotated.
- **Negative**: around a point at least 0.015 away, also randomly rotated.

**Network.** A T-Net predicts a 3×3 transformation that aligns the input. Shared MLP layers (32 to 512 channels), max pooling and two fully connected layers then produce the descriptor.

**Training.** Triplet loss with a margin of 0.2, Adam with a learning rate of 0.005, 45 epochs and a batch size of 50. The weights with the lowest validation loss are kept.

**Test.** ISS keypoints are detected on a model not seen in training and matched to the noisy copy by descriptor distance. A match is correct if it lies within 0.02 of the true point.

The parts implemented here are triplet sampling, the network's layers and forward pass, and the triplet loss.

## Files

| File | Contents |
|---|---|
| [tinypointnet_descriptors.ipynb](tinypointnet_descriptors.ipynb) | Full notebook with outputs |
| `tinypointnetmodel.yml` | Trained weights (a PyTorch state dict, despite the extension) |
| [docs/report.pdf](docs/report.pdf) | Short report |

## Run

The notebook was written for Google Colab with a GPU.

1. Get the dataset from the link at the top of the notebook.
2. Put it in your Google Drive as `3dshapes/`, with `train`, `valid` and `test` subfolders of PLY meshes.
3. Open the notebook in Colab and run all cells.

To use the trained weights, copy `tinypointnetmodel.yml` to the root of your Drive and skip the training cell.

## Results

| Metric | Value |
|---|---|
| Best validation loss | 0.116 (epoch 26) |
| Matching accuracy | 58.3% (21 of 36 keypoints) |

The network was trained on the Stanford bunny, dragon and Armadillo, and tested on the Happy Buddha. The report shows 57.1% because it comes from a separate run.

## Known limitations

- The network outputs only 3 values per point, and the test code compares just the first one. Using the full output, or a larger descriptor, is the obvious next step.
- During training, descriptor distances are computed along the batch dimension instead of the descriptor dimension. This probably contributes to the unstable loss.
- Validation uses the same models as training, so the validation loss says little about unseen shapes.
- The test uses a single model and 36 keypoints, so the accuracy is a rough estimate.

## Reference

C. R. Qi et al., "PointNet: Deep Learning on Point Sets for 3D Classification and Segmentation", *CVPR*, 2017.
