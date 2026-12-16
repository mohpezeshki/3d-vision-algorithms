#include "Registration.h"

struct PointDistance
{
  ////////////////////////////////////////////////////////////////////////////////////////////////////
  // This class should include an auto-differentiable cost function.
  // To rotate a point given an axis-angle rotation, use
  // the Ceres function:
  // AngleAxisRotatePoint(...) (see ceres/rotation.h)
  // Similarly to the Bundle Adjustment case initialize the struct variables with the source and  the target point.
  // You have to optimize only the 6-dimensional array (rx, ry, rz, tx ,ty, tz).
  // WARNING: When dealing with the AutoDiffCostFunction template parameters,
  // pay attention to the order of the template parameters
  ////////////////////////////////////////////////////////////////////////////////////////////////////

  PointDistance(const Eigen::Vector3d &source_point, const Eigen::Vector3d &target_point)
      : source_point_(source_point), target_point_(target_point) {}

  template <typename T>
  bool operator()(const T *const rotation, const T *const translation, T *residuals) const
  {
    Eigen::Matrix<T, 3, 3> rotation_matrix;
    ceres::AngleAxisToRotationMatrix(rotation, rotation_matrix.data());
    Eigen::Matrix<T, 3, 1> t = Eigen::Map<const Eigen::Matrix<T, 3, 1>>(translation);

    Eigen::Matrix<T, 3, 1> source_transformed = (rotation_matrix * source_point_.cast<T>());
    source_transformed += t;

    residuals[0] = source_transformed.x() - target_point_.x();
    residuals[1] = source_transformed.y() - target_point_.y();
    residuals[2] = source_transformed.z() - target_point_.z();

    return true;
  }

  static ceres::CostFunction *Create(const Eigen::Vector3d &source_point, const Eigen::Vector3d &target_point)
  {
    return new ceres::AutoDiffCostFunction<PointDistance, 3, 3, 3>(
        new PointDistance(source_point, target_point));
  }

  const Eigen::Vector3d &source_point_;
  const Eigen::Vector3d &target_point_;
};

Registration::Registration(std::string cloud_source_filename, std::string cloud_target_filename)
{
  open3d::io::ReadPointCloud(cloud_source_filename, source_);
  open3d::io::ReadPointCloud(cloud_target_filename, target_);
  Eigen::Vector3d gray_color;
  source_for_icp_ = source_;
}

Registration::Registration(open3d::geometry::PointCloud cloud_source, open3d::geometry::PointCloud cloud_target)
{
  source_ = cloud_source;
  target_ = cloud_target;
  source_for_icp_ = source_;
}

void Registration::draw_registration_result()
{
  // clone input
  open3d::geometry::PointCloud source_clone = source_;
  open3d::geometry::PointCloud target_clone = target_;

  // different color
  Eigen::Vector3d color_s;
  Eigen::Vector3d color_t;

  color_s << 1, 0.706, 0;
  color_t << 0, 0.651, 0.929;

  target_clone.PaintUniformColor(color_t);
  source_clone.PaintUniformColor(color_s);
  source_clone.Transform(transformation_);

  auto src_pointer = std::make_shared<open3d::geometry::PointCloud>(source_clone);
  auto target_pointer = std::make_shared<open3d::geometry::PointCloud>(target_clone);
  open3d::visualization::DrawGeometries({src_pointer, target_pointer});
  return;
}

void Registration::execute_icp_registration(double threshold, int max_iteration, double relative_rmse, std::string mode)
{
  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // ICP main loop
  // Check convergence criteria and the current iteration.
  // If mode=="svd" use get_svd_icp_transformation if mode=="lm" use get_lm_icp_transformation.
  // Remember to update transformation_ class variable, you can use source_for_icp_ to store transformed 3d points.
  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////

  int progress = 0;
  for (int i = 0; i < max_iteration; i++)
  {
    progress++;
    std::cout << progress << " / " << max_iteration << std::endl;
    source_for_icp_ = source_;
    const auto closest_point = find_closest_point(threshold);
    double previous_rmse = compute_rmse();
    Eigen::Matrix4d transform;

    if (mode == "svd")
    {
      transform = get_svd_icp_transformation(std::get<0>(closest_point), std::get<1>(closest_point));
    }
    else
    {
      transform = get_lm_icp_registration(std::get<0>(closest_point), std::get<1>(closest_point));
    }
    source_.Transform(transform);

    double new_rmse = compute_rmse();
    if (new_rmse < previous_rmse)
    {
      transformation_ = transform;
    }
    else
    {
      source_ = source_for_icp_;
    }
  }
  return;
}

std::tuple<std::vector<size_t>, std::vector<size_t>, double> Registration::find_closest_point(double threshold)
{ ////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // Find source and target indices: for each source point find the closest one in the target and discard if their
  // distance is bigger than threshold
  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////

  std::vector<size_t> target_indices;
  std::vector<size_t> source_indices;
  Eigen::Vector3d source_point;
  double rmse;

  open3d::geometry::KDTreeFlann target_kd_tree(target_);
  open3d::geometry::PointCloud source_clone = source_;
  std::vector<int> idx(1);
  std::vector<double> dist2(1);

  for (size_t i = 0; i < source_clone.points_.size(); ++i)
  {
    source_point = source_clone.points_[i];
    target_kd_tree.SearchKNN(source_point, 1, idx, dist2);

    if (dist2[0] < threshold)
    {
      rmse = rmse * i / (i + 1) + dist2[0] / (i + 1);
      source_indices.push_back(static_cast<int>(i));
      target_indices.push_back(static_cast<int>(idx[0]));
    }
  }
  return {source_indices, target_indices, rmse};
}

open3d::geometry::PointCloud getPointCloudFromIndices(open3d::geometry::PointCloud point_cloud, std::vector<size_t> indices)
{
  open3d::geometry::PointCloud subset_point_cloud;
  for (int index : indices)
  {
    subset_point_cloud.points_.push_back(point_cloud.points_[index]);
  }

  return subset_point_cloud;
}

Eigen::Matrix4d Registration::get_svd_icp_transformation(std::vector<size_t> source_indices, std::vector<size_t> target_indices)
{

  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // Find point clouds centroids and subtract them.
  // Use SVD (Eigen::JacobiSVD<Eigen::MatrixXd>) to find best rotation and translation matrix.
  // Use source_indices and target_indices to extract point to compute the 3x3 matrix to be decomposed.
  // Remember to manage the special reflection case.
  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////

  open3d::geometry::PointCloud sourcePointCloud = getPointCloudFromIndices(source_, source_indices);
  open3d::geometry::PointCloud targetPointCloud = getPointCloudFromIndices(target_, target_indices);

  // Convert the point clouds to Eigen matrices
  Eigen::Matrix<double, 3, Eigen::Dynamic> sourcePoints(3, sourcePointCloud.points_.size());
  Eigen::Matrix<double, 3, Eigen::Dynamic> targetPoints(3, targetPointCloud.points_.size());

  for (size_t i = 0; i < sourcePointCloud.points_.size(); ++i)
  {
    sourcePoints.col(i) << sourcePointCloud.points_[i].x(), sourcePointCloud.points_[i].y(), sourcePointCloud.points_[i].z();
  }

  for (size_t i = 0; i < targetPointCloud.points_.size(); ++i)
  {
    targetPoints.col(i) << targetPointCloud.points_[i].x(), targetPointCloud.points_[i].y(), targetPointCloud.points_[i].z();
  }

  // Compute the centroids of the point clouds
  Eigen::Vector3d sourceCentroid = sourcePoints.rowwise().mean();
  Eigen::Vector3d targetCentroid = targetPoints.rowwise().mean();

  // Subtract the centroids from the point clouds
  Eigen::MatrixXd centeredSourcePoints = sourcePoints.colwise() - sourceCentroid;
  Eigen::MatrixXd centeredTargetPoints = targetPoints.colwise() - targetCentroid;

  // Compute the covariance matrix
  Eigen::MatrixXd covarianceMatrix = centeredSourcePoints * centeredTargetPoints.transpose();

  // Perform SVD on the covariance matrix
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(covarianceMatrix, Eigen::ComputeFullU | Eigen::ComputeFullV);

  // Compute the rotation matrix (R) and translation vector (t)
  Eigen::Matrix3d rotationMatrix = svd.matrixV() * svd.matrixU().transpose();
  if (rotationMatrix.determinant() < 0)
  {
    Eigen::Matrix3d reflectionMatrix = Eigen::Matrix3d::Identity();
    reflectionMatrix(2, 2) = -1;
    rotationMatrix = svd.matrixV() * reflectionMatrix * svd.matrixU().transpose();
  }
  Eigen::Vector3d translationVector = targetCentroid - rotationMatrix * sourceCentroid;

  Eigen::Matrix4d transformation = Eigen::Matrix4d::Identity(4, 4);
  transformation.block<3, 3>(0, 0) = rotationMatrix;
  transformation.block<3, 1>(0, 3) = translationVector;
  return transformation;
}

Eigen::Matrix4d Registration::get_lm_icp_registration(std::vector<size_t> source_indices, std::vector<size_t> target_indices)
{
  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // Use LM (Ceres) to find best rotation and translation matrix.
  // Remember to convert the euler angles in a rotation matrix, store it coupled with the final translation on:
  // Eigen::Matrix4d transformation.
  // The first three elements of std::vector<double> transformation_arr represent the euler angles, the last ones
  // the translation.
  // use source_indices and target_indices to extract point to compute the matrix to be decomposed.
  ////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // Select the subset of points based on the given indices
  open3d::geometry::PointCloud sourcePointCloud = getPointCloudFromIndices(source_, source_indices);
  open3d::geometry::PointCloud targetPointCloud = getPointCloudFromIndices(target_, target_indices);

  // Create the problem
  ceres::Problem problem;

  double rotation[3] = {0.0};
  double translation[3] = {0.0};

  problem.AddParameterBlock(rotation, 3);
  problem.AddParameterBlock(translation, 3);

  for (size_t i = 0; i < sourcePointCloud.points_.size(); ++i)
  {

    const Eigen::Vector3d &source_point = sourcePointCloud.points_[i];
    const Eigen::Vector3d &target_point = targetPointCloud.points_[i];
    ceres::CostFunction *cost_function = PointDistance::Create(source_point, target_point);
    problem.AddResidualBlock(cost_function, nullptr, rotation, translation);

  }
  // Set the options and solve the problem
  ceres::Solver::Options options;
  options.max_num_iterations = 50;
  options.linear_solver_type = ceres::DENSE_QR;

  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  // Obtain the optimized transformation
  Eigen::Matrix4d transformation_matrix = Eigen::Matrix4d::Identity();

  Eigen::Matrix3d rotation_matrix;
  ceres::AngleAxisToRotationMatrix(rotation, rotation_matrix.data());

  transformation_matrix.block(0, 0, 3, 3) = rotation_matrix;
  transformation_matrix.block(0, 3, 3, 1) = Eigen::Map<Eigen::Vector3d>(translation);

  // Eigen::Matrix4d transformation_matrix = Eigen::Matrix4d::Identity();
  return transformation_matrix;
}

void Registration::set_transformation(Eigen::Matrix4d init_transformation)
{
  transformation_ = init_transformation;
}

Eigen::Matrix4d Registration::get_transformation()
{
  return transformation_;
}

double Registration::compute_rmse()
{
  open3d::geometry::KDTreeFlann target_kd_tree(target_);
  open3d::geometry::PointCloud source_clone = source_;
  source_clone.Transform(transformation_);
  int num_source_points = source_clone.points_.size();
  Eigen::Vector3d source_point;
  std::vector<int> idx(1);
  std::vector<double> dist2(1);
  double mse;
  for (size_t i = 0; i < num_source_points; ++i)
  {
    source_point = source_clone.points_[i];
    target_kd_tree.SearchKNN(source_point, 1, idx, dist2);
    mse = mse * i / (i + 1) + dist2[0] / (i + 1);
  }

  return sqrt(mse);
}

void Registration::write_tranformation_matrix(std::string filename)
{
  std::ofstream outfile(filename);
  if (outfile.is_open())
  {
    outfile << transformation_;
    outfile.close();
  }
}

void Registration::save_merged_cloud(std::string filename)
{
  // clone input
  open3d::geometry::PointCloud source_clone = source_;
  open3d::geometry::PointCloud target_clone = target_;

  source_clone.Transform(transformation_);
  open3d::geometry::PointCloud merged = target_clone + source_clone;
  open3d::io::WritePointCloud(filename, merged);
}
