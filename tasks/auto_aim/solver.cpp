// 大作业：solver 实现（装甲板 3D 建模 + PnP 解算）
// 你需要按 solver.hpp 中的接口完成：
//   1. 构造函数：从 config_path 的 yaml 读取相机内参 camera_matrix 与畸变系数
//      distort_coeffs，并建立装甲板 3D 模型 object_points_
//      （局部系：x=法线、y=水平、z=竖直向上；尺寸：宽 0.133m、高 0.057m）
//   2. solve()：对传入的 Armor 用 solvePnP 解算，把结果写入
//      armor.xyz_in_camera（位置，m）与 armor.ypr_in_camera（旋转矩阵）
//   3. project_armor()：把装甲板 3D 模型投影回图像，得到四个角点的像素坐标

#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <vector>

namespace auto_aim
{
namespace
{
constexpr double ARMOR_WIDTH = 0.133;   // m，两灯条中心连线宽
constexpr double ARMOR_HEIGHT = 0.057;  // m，灯条高
}  // namespace

Solver::Solver(const std::string & config_path)
{
  auto yaml = YAML::LoadFile(config_path);

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();

  camera_matrix_ = cv::Mat(3, 3, CV_64F, camera_matrix_data.data()).clone();
  distort_coeffs_ =
    cv::Mat(1, static_cast<int>(distort_coeffs_data.size()), CV_64F, distort_coeffs_data.data())
      .clone();

  // 局部坐标系：x=法线（指向车体内部）、y=水平、z=竖直向上。
  // 角点顺序与 Armor::points 一致：left.top -> right.top -> right.bottom -> left.bottom
  object_points_ = {
    {0.0f, static_cast<float>(ARMOR_WIDTH / 2), static_cast<float>(ARMOR_HEIGHT / 2)},
    {0.0f, static_cast<float>(-ARMOR_WIDTH / 2), static_cast<float>(ARMOR_HEIGHT / 2)},
    {0.0f, static_cast<float>(-ARMOR_WIDTH / 2), static_cast<float>(-ARMOR_HEIGHT / 2)},
    {0.0f, static_cast<float>(ARMOR_WIDTH / 2), static_cast<float>(-ARMOR_HEIGHT / 2)}};
}

void Solver::solve(Armor & armor) const
{
  cv::Vec3d rvec, tvec;
  auto ok = cv::solvePnP(
    object_points_, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);
  if (!ok) {
    armor.xyz_in_camera.setZero();
    armor.ypr_in_camera.setIdentity();
    return;
  }

  armor.xyz_in_camera = Eigen::Vector3d(tvec[0], tvec[1], tvec[2]);

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  armor.ypr_in_camera = R_armor2camera;
}

std::vector<cv::Point2f> Solver::project_armor(const Armor & armor) const
{
  return project_armor(armor.xyz_in_camera, armor.ypr_in_camera);
}

std::vector<cv::Point2f> Solver::project_armor(
  const Eigen::Vector3d & xyz_in_camera, const Eigen::Matrix3d & ypr_in_camera) const
{
  cv::Mat R_armor2camera;
  cv::eigen2cv(ypr_in_camera, R_armor2camera);
  cv::Mat rvec;
  cv::Rodrigues(R_armor2camera, rvec);
  cv::Vec3d tvec(xyz_in_camera[0], xyz_in_camera[1], xyz_in_camera[2]);

  std::vector<cv::Point2f> points;
  cv::projectPoints(object_points_, rvec, tvec, camera_matrix_, distort_coeffs_, points);
  return points;
}

}  // namespace auto_aim
