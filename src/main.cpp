// ============================================================
// 大作业：主程序 standard
// 目标：detector -> solver 整条链路：识别敌方红色装甲板，并标记出
//       四块装甲板位置（识别到的主装甲板标识不得同于其他装甲板）。
//
// 你需要完成（可参考 tests/smoke_test.cpp 的模块用法）：
//   1. 构造 auto_aim::Detector 与 auto_aim::Solver（都传入 config_path）
//   2. 输入源：按 yaml 的 source_type 切换
//        - "hikrobot"：io::Camera（海康相机，封装见 io/camera.hpp）
//        - "video"    ：cv::VideoCapture（离线视频）
//      封装成统一读取函数（如 read_frame(cv::Mat &)）
//   3. 主循环：
//        - 读帧 -> detector.detect(img) 得到候选装甲板
//        - 选置信度最高的一块 -> solver.solve() 解出相机系下位姿
//        - 画出识别到的装甲板（solver.project_armor 投影回图像）
//        - 以识别到的装甲板为基准，推出车体上其余三块装甲板并画出
//          （车体中心到装甲板中心距离 0.210m，绕车体竖直轴旋转 90/180/270 度）
//        - cv::imshow 显示，Esc 或 q 退出
//   4. 在 CMakeLists.txt 中把 standard 可执行目标加回来
//
// 提示：
//   - tools::draw_points / tools::logger 可直接使用
//   - 离线视频建议按帧率限速播放（避免几秒就播完）
//   - 识别不到时先检查 configs/auto_aim.yaml 的 enemy_color 与 threshold
// ============================================================

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <thread>

#include <Eigen/Geometry>

#include "io/camera.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/auto_aim.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = tools::load(config_path);

  auto source_type = yaml["source_type"].as<std::string>();
  auto video_path = yaml["video_path"].as<std::string>();
  auto video_playback_fps =
    yaml["video_playback_fps"] ? yaml["video_playback_fps"].as<double>() : 0.0;
  auto video_loop = yaml["video_loop"] ? yaml["video_loop"].as<bool>() : false;

  // 构造识别器与解算器
  auto_aim::Detector detector(config_path);
  auto_aim::Solver solver(config_path);

  // 输入源：海康相机或离线视频
  const bool use_video = (source_type == "video");
  cv::VideoCapture video;
  std::unique_ptr<io::Camera> camera;

  if (source_type == "hikrobot") {
    try {
      camera = std::make_unique<io::Camera>(config_path);
    } catch (const std::exception & e) {
      tools::logger()->error("Failed to open hikrobot camera: {}", e.what());
      return 1;
    }
  } else if (use_video) {
    video.open(video_path);
    if (!video.isOpened()) {
      tools::logger()->error("Failed to open video: {}", video_path);
      return 1;
    }
  } else {
    tools::logger()->error("Unknown source_type: {}", source_type);
    return 1;
  }

  // 统一读取一帧：视频直接读帧，相机返回最近时间戳的一帧
  auto read_frame = [&](cv::Mat & img) -> bool {
    if (use_video) return video.read(img);
    std::chrono::steady_clock::time_point timestamp;
    camera->read(img, timestamp);
    return !img.empty();
  };

  // 离线视频按原始帧率（或 yaml 指定帧率）限速播放
  double playback_fps = video_playback_fps;
  if (use_video && playback_fps <= 0) {
    playback_fps = video.get(cv::CAP_PROP_FPS);
    if (!(playback_fps > 0)) playback_fps = 30.0;
  }
  const auto frame_period =
    std::chrono::duration<double>(use_video ? 1.0 / playback_fps : 0.0);

  // 车体中心到装甲板中心距离为固定值，不参数化
  constexpr double VEHICLE_CENTER_TO_ARMOR = 0.210;  // m
  // 识别到的主装甲板画绿色，其余三块画黄色（BGR）
  const cv::Scalar MAIN_COLOR(0, 255, 0);
  const cv::Scalar OTHER_COLOR(0, 255, 255);
  const int thickness = 2;

  cv::Mat img;
  while (!exiter.exit()) {
    auto frame_start = std::chrono::steady_clock::now();

    if (!read_frame(img)) {
      if (!use_video) continue;
      if (!video_loop) break;
      video.set(cv::CAP_PROP_POS_FRAMES, 0);
      continue;
    }

    auto armors = detector.detect(img);
    if (!armors.empty()) {
      // 选置信度最高的一块作为主装甲板
      auto best = std::max_element(
        armors.begin(), armors.end(),
        [](const auto_aim::Armor & a, const auto_aim::Armor & b) {
          return a.confidence < b.confidence;
        });

      solver.solve(*best);
      if (best->xyz_in_camera[2] > 0) {
        // 主装甲板：把解算出的 3D 模型投影回图像
        auto main_points = solver.project_armor(*best);
        tools::draw_points(img, main_points, MAIN_COLOR, thickness);

        // 以主装甲板为基准推出车体上其余三块装甲板：
        // 车体中心 C = 主装甲板中心 + 0.210m * 法线（指向车体内部）
        // 其余三块 = C + 绕车体竖直轴旋转 (90/180/270) 度后的主装甲板偏移
        const auto & xyz = best->xyz_in_camera;
        const auto & R_armor2camera = best->ypr_in_camera;
        Eigen::Vector3d center = xyz + VEHICLE_CENTER_TO_ARMOR * R_armor2camera.col(0);
        Eigen::Vector3d to_main = xyz - center;
        Eigen::Vector3d up = R_armor2camera.col(2).normalized();

        for (int i = 1; i < 4; i++) {
          double angle = i * CV_PI / 2;
          Eigen::Matrix3d R_rot = Eigen::AngleAxisd(angle, up).toRotationMatrix();
          Eigen::Vector3d other_xyz = center + R_rot * to_main;
          if (other_xyz[2] <= 0) continue;
          Eigen::Matrix3d other_R = R_rot * R_armor2camera;
          auto other_points = solver.project_armor(other_xyz, other_R);
          tools::draw_points(img, other_points, OTHER_COLOR, thickness);
        }
      }
    }

    cv::imshow("auto_aim", img);
    int key = cv::waitKey(1);
    if (key == 27 || key == 'q' || key == 'Q') break;

    if (use_video) {
      auto elapsed = std::chrono::steady_clock::now() - frame_start;
      std::this_thread::sleep_for(frame_period - elapsed);
    }
  }

  cv::destroyAllWindows();

  return 0;
}
