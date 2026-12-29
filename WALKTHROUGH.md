# 逐行讲解：solver.cpp 与 main.cpp

> 对应仓库 `tasks/auto_aim/solver.cpp`（85 行）和 `src/main.cpp`（182 行）。
> 行号与当前代码一致；每段说明「这一行做什么、为什么、怎么改」。

---

## 一、`tasks/auto_aim/solver.cpp`

### 1. 顶部注释与头文件（1–17 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 1–8 | 题目注释 | 原始作业要求，说明要实现构造函数、`solve()`、`project_armor()`，保留即可 |
| 10 | `#include "solver.hpp"` | 引入 `Solver` 类声明；同时带来 `Eigen::Matrix3d/Vector3d`、`opencv2/core/eigen.hpp`（`cv2eigen` / `eigen2cv`）和 `Armor` |
| 12 | `#include <yaml-cpp/yaml.h>` | 用来在构造函数里读 `configs/auto_aim.yaml` |
| 14 | `#include <vector>` | 用 `std::vector<double>` 接 yaml 数组、`std::vector<cv::Point2f>` 返回投影点 |
| 16–17 | `namespace auto_aim {` | 与头文件保持一致，所有类成员都定义在这个命名空间里 |

### 2. 固定尺寸常量（18–22 行）

```cpp
namespace
{
constexpr double ARMOR_WIDTH = 0.133;   // m，两灯条中心连线宽
constexpr double ARMOR_HEIGHT = 0.057;  // m，灯条高
}  // namespace
```

| 行 | 说明 |
| --- | --- |
| 18–22 | 匿名命名空间 → 只在当前 `.cpp` 内部可见的编译期常量。`0.133` 和 `0.057` 是题目给的装甲板真实尺寸（m），README 说明「尺寸为代码内固定值，不参数化」，所以不放进 yaml |

### 3. 构造函数 `Solver::Solver`（24–43 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 24–25 | `Solver::Solver(const std::string & config_path)` | 构造函数：`main` 里 `Solver solver(config_path)` 时调用，传入 yaml 路径 |
| 26 | `auto yaml = YAML::LoadFile(config_path);` | 读入整份 yaml。注意这里直接 `YAML::LoadFile`，文件不存在会抛异常（`main` 里构造前已通过 `tools::load` 检查过配置） |
| 28 | `auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();` | 取 9 个内参数（行优先：`fx,0,cx, 0,fy,cy, 0,0,1`） |
| 29 | `auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();` | 取 5 个畸变系数 `k1,k2,p1,p2,k3` |
| 31 | `camera_matrix_ = cv::Mat(3, 3, CV_64F, camera_matrix_data.data()).clone();` | 用 vector 的数据指针包一个 3×3 `double` 的 `cv::Mat`；`.clone()` 深拷贝一份，避免 `camera_matrix_data` 离开作用域后悬空（成员 `camera_matrix_` 是 `cv::Mat`，负责自己的内存） |
| 32–34 | `distort_coeffs_ = cv::Mat(1, static_cast<int>(distort_coeffs_data.size()), CV_64F, distort_coeffs_data.data()).clone();` | 畸变系数做成 1×N 的 `CV_64F` 矩阵（N 由 yaml 长度决定，这里是 5）；同样 `.clone()` 深拷贝，格式要 `CV_64F` 才配得上相机矩阵 |
| 36–37 | 坐标系注释 | 记录约定：局部系 `x=法线（指向车体内部）、y=水平向图像左、z=竖直向上`；角点顺序与 `Armor::points` 对齐 |
| 38–42 | `object_points_ = { ... };` | 装甲板 3D 模型四个角点（局部坐标，m）。顺序必须与 `Armor::points` 一一对应：<br>`{0, +W/2, +H/2}` ↔ `left.top`（左灯条上端）<br>`{0, -W/2, +H/2}` ↔ `right.top`<br>`{0, -W/2, -H/2}` ↔ `right.bottom`<br>`{0, +W/2, -H/2}` ↔ `left.bottom`<br>这里 `+y` 对应图像左侧、`+z` 对应图像上方；`x=0` 是因为装甲板是个平面，放在局部 `x=0` 平面上 |
| 43 | `}` | 构造函数结束 |

### 4. `Solver::solve`（45–64 行）：2D 角点 → 3D 位姿

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 45 | `void Solver::solve(Armor & armor) const` | 对 `armor` 就地写入解算结果；`const` 表示不修改 `Solver` 自身成员 |
| 47 | `cv::Vec3d rvec, tvec;` | 输出容器：`rvec` 旋转向量（3×1）、`tvec` 平移向量（装甲板中心在相机系下位置，m） |
| 48–50 | `auto ok = cv::solvePnP(object_points_, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false, cv::SOLVEPNP_IPPE);` | 核心调用：用 4 个 3D 模型点 ↔ 图像上 4 个 2D 角点，求相机位姿。<br>• `armor.points` 是 detector 存进去的 4 个像素点（左灯条上端→右灯条上端→右灯条下端→左灯条下端）<br>• `camera_matrix_`/`distort_coeffs_` 是内参和畸变<br>• 第 7 个参数 `useExtrinsicGuess=false`：不提供初始猜测<br>• `SOLVEPNP_IPPE`：针对**平面目标**的 PnP 算法，适合 133×57mm 的小装甲板<br>• 返回值 `ok` 表示是否解算成功 |
| 51–55 | `if (!ok) { armor.xyz_in_camera.setZero(); armor.ypr_in_camera.setIdentity(); return; }` | 解算失败保护：位置清零（`main` 用 `xyz[2] > 0` 把它视为无效解跳过）、姿态置单位阵，然后返回，避免后续用上脏数据 |
| 57 | `armor.xyz_in_camera = Eigen::Vector3d(tvec[0], tvec[1], tvec[2]);` | 把 OpenCV 的 `Vec3d` 转成 Eigen 向量存起来（x 右、y 下、z 前，单位 m） |
| 59 | `cv::Mat rmat;` | 存旋转矩阵 |
| 60 | `cv::Rodrigues(rvec, rmat);` | 旋转向量 → 3×3 旋转矩阵（Rodrigues 公式） |
| 61 | `Eigen::Matrix3d R_armor2camera;` | Eigen 版 3×3 矩阵 |
| 62 | `cv::cv2eigen(rmat, R_armor2camera);` | OpenCV Mat → Eigen 矩阵转换 |
| 63 | `armor.ypr_in_camera = R_armor2camera;` | 存进 `armor.ypr_in_camera`。它叫 ypr 但存的是旋转矩阵：**列 0=装甲板法线（指向车体内部）、列 1=水平轴、列 2=竖直向上轴** |
| 64 | `}` | 结束 `solve` |

### 5. `Solver::project_armor`（66–83 行）：3D 位姿 → 像素角点

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 66–69 | `std::vector<cv::Point2f> Solver::project_armor(const Armor & armor) const { return project_armor(armor.xyz_in_camera, armor.ypr_in_camera); }` | 便捷重载：直接用 `armor` 里已有的位置和姿态去投影（主装甲板绘制用） |
| 71–73 | `Solver::project_armor(const Eigen::Vector3d & xyz_in_camera, const Eigen::Matrix3d & ypr_in_camera) const` | 通用重载：给定任意位置和旋转矩阵都能投影（主程序推出来的其余三块用这个） |
| 74 | `cv::Mat R_armor2camera;` | 接收转换后的旋转矩阵 |
| 75 | `cv::eigen2cv(ypr_in_camera, R_armor2camera);` | Eigen → OpenCV Mat |
| 76 | `cv::Mat rvec;` | 存放旋转向量 |
| 77 | `cv::Rodrigues(R_armor2camera, rvec);` | 旋转矩阵 → 旋转向量（`projectPoints` 需要的是 rvec） |
| 78 | `cv::Vec3d tvec(xyz_in_camera[0], xyz_in_camera[1], xyz_in_camera[2]);` | Eigen 位置 → OpenCV `Vec3d` |
| 80 | `std::vector<cv::Point2f> points;` | 输出容器 |
| 81 | `cv::projectPoints(object_points_, rvec, tvec, camera_matrix_, distort_coeffs_, points);` | 核心：把 4 个 3D 模型点按相机内参、畸变投影成 4 个像素点；返回顺序与 `object_points_` 相同（左上、右上、右下、左下） |
| 82–83 | `return points; }` | 返回给调用方（`main` 拿去画多边形） |
| 85 | `}  // namespace auto_aim` | 命名空间结束 |

**怎么用（在别处调用）**

```cpp
auto_aim::Solver solver(config_path);
solver.solve(armor);                    // 写入 armor.xyz_in_camera / armor.ypr_in_camera
auto pts = solver.project_armor(armor); // 用解算结果投影
auto pts2 = solver.project_armor(xyz, R); // 用任意位姿投影（推出来的装甲板）
```

---

## 二、`src/main.cpp`

### 1. 顶部注释（1–25 行）

原作业需求说明，逐条写了要做什么（构造 Detector/Solver、按 `source_type` 切输入源、主循环、加回 `standard` 目标），保留原样。

### 2. 头文件（27–46 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 27 | `#include <opencv2/opencv.hpp>` | OpenCV 总头：`cv::Mat`、`VideoCapture`、`CommandLineParser`、`imshow`、`waitKey`、`destroyAllWindows`、`CAP_PROP_*` 等都用它 |
| 29 | `#include <algorithm>` | `std::max_element`（选置信度最高的装甲板） |
| 30 | `#include <chrono>` | 计时：`steady_clock`、`duration`（视频限速） |
| 31 | `#include <cmath>` | 数学函数（`CV_PI` 来自 OpenCV，但留着头文件无害） |
| 32 | `#include <exception>` | 捕获 `std::exception`（相机构造失败的 try/catch） |
| 33 | `#include <memory>` | `std::unique_ptr` / `std::make_unique`（相机对象） |
| 34 | `#include <string>` | 配置路径、源类型等字符串 |
| 35 | `#include <thread>` | `std::this_thread::sleep_for`（视频帧率限速） |
| 37 | `#include <Eigen/Geometry>` | `Eigen::AngleAxisd`（绕轴旋转） |
| 39 | `#include "io/camera.hpp"` | `io::Camera`（海康相机封装） |
| 40 | `#include "tasks/auto_aim/armor.hpp"` | `auto_aim::Armor` 的字段名（`confidence`、`xyz_in_camera` 等） |
| 41 | `#include "tasks/auto_aim/detector.hpp"` | `auto_aim::Detector` |
| 42 | `#include "tasks/auto_aim/solver.hpp"` | `auto_aim::Solver` |
| 43 | `#include "tools/exiter.hpp"` | `tools::Exiter`（Ctrl+C 退出标志） |
| 44 | `#include "tools/img_tools.hpp"` | `tools::draw_points`（画多边形） |
| 45 | `#include "tools/logger.hpp"` | `tools::logger()`（日志输出） |
| 46 | `#include "tools/yaml.hpp"` | `tools::load`（读 yaml，失败会打日志并退出） |

### 3. 命令行参数声明（48–50 行）

```cpp
const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/auto_aim.yaml | 位置参数，yaml配置文件路径 }";
```

| 行 | 说明 |
| --- | --- |
| 48–50 | OpenCV `CommandLineParser` 的格式：`{名称/别名 | 默认值 | 说明}`。第 1 项支持 `--help`/`-h`/`--usage`/`-?`；第 2 项开头的 `@` 表示**位置参数**：不写时默认 `configs/auto_aim.yaml`，也可以这样传：`./build/standard /path/to/xxx.yaml` |

### 4. `main` 函数：初始化（52–73 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 52 | `int main(int argc, char * argv[])` | 程序入口 |
| 54 | `tools::Exiter exiter;` | 创建全局退出标志对象：内部注册 `SIGINT` 信号处理，`Ctrl+C` 时 `exiter.exit()` 变 true。注意它全局只能构造一次（重复构造会抛异常） |
| 56 | `cv::CommandLineParser cli(argc, argv, keys);` | 解析命令行 |
| 57 | `auto config_path = cli.get<std::string>(0);` | 取第 0 个位置参数（配置路径），没给就是默认值 |
| 58–61 | `if (cli.has("help") || config_path.empty()) { cli.printMessage(); return 0; }` | 用户请求 `--help` 或路径为空 → 打印帮助并退出 |
| 63 | `auto yaml = tools::load(config_path);` | 读 yaml（`tools::load` 失败会打日志并 `exit(1)`） |
| 65 | `auto source_type = yaml["source_type"].as<std::string>();` | 输入源类型：`"hikrobot"` 或 `"video"` |
| 66 | `auto video_path = yaml["video_path"].as<std::string>();` | 离线视频路径 |
| 67–68 | `auto video_playback_fps = yaml["video_playback_fps"] ? yaml["video_playback_fps"].as<double>() : 0.0;` | 取播放帧率；yaml 里没这个 key 时给默认 0.0（三元里 `yaml["key"]` 可判空节点） |
| 69 | `auto video_loop = yaml["video_loop"] ? yaml["video_loop"].as<bool>() : false;` | 是否循环播放；缺省 false |
| 72 | `auto_aim::Detector detector(config_path);` | 构造检测器：读检测参数 + 加载 ONNX 模型 + 创建 `patterns/` 目录 |
| 73 | `auto_aim::Solver solver(config_path);` | 构造解算器：读相机内参 + 建 3D 模型 |

### 5. 输入源准备（75–96 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 76 | `const bool use_video = (source_type == "video");` | 提前算好标志，后续分支都用它 |
| 77 | `cv::VideoCapture video;` | 视频读取对象（默认未打开） |
| 78 | `std::unique_ptr<io::Camera> camera;` | 相机对象指针（只有 hikrobot 分支才构造） |
| 80–86 | `if (source_type == "hikrobot") { try { camera = std::make_unique<io::Camera>(config_path); } catch (const std::exception & e) { ... return 1; } }` | 海康相机：构造 `io::Camera`（内部读 `camera_name`/`exposure_ms` 等并打开相机）；抛异常时打日志返回 1 |
| 87–92 | `} else if (use_video) { video.open(video_path); if (!video.isOpened()) { ... return 1; } }` | 离线视频：打开文件，检查是否成功 |
| 93–96 | `} else { tools::logger()->error("Unknown source_type: {}", source_type); return 1; }` | 其他值报错退出 |

### 6. 统一读帧 lambda（98–104 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 99 | `auto read_frame = [&](cv::Mat & img) -> bool {` | lambda 捕获全部外部变量（引用方式）；入参是待填充的帧，返回是否读到帧。把两种来源封装成同一个接口，后面主循环就不用区分了 |
| 100 | `if (use_video) return video.read(img);` | 视频：`read` 成功返回 true 并填充 `img`，到尾或失败返回 false |
| 101 | `std::chrono::steady_clock::time_point timestamp;` | 相机读帧需要时间戳输出（`read` 接口要求） |
| 102 | `camera->read(img, timestamp);` | 相机：从内部队列阻塞取最新一帧并填充 `img` |
| 103 | `return !img.empty();` | 相机帧为空视为失败 |
| 104 | `};` | lambda 结束 |

### 7. 视频播放帧率计算（106–113 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 107 | `double playback_fps = video_playback_fps;` | 先取 yaml 配置值 |
| 108–111 | `if (use_video && playback_fps <= 0) { playback_fps = video.get(cv::CAP_PROP_FPS); if (!(playback_fps > 0)) playback_fps = 30.0; }` | yaml 写 0 表示「用视频自带帧率」：从 `VideoCapture` 查询；某些容器拿不到（0/NaN）就兜底 30fps |
| 112–113 | `const auto frame_period = std::chrono::duration<double>(use_video ? 1.0 / playback_fps : 0.0);` | 每帧应耗时 = 1/fps 秒；用 `duration<double>` 表示。相机分支用不到，给 0 |

### 8. 绘制常量（115–120 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 116 | `constexpr double VEHICLE_CENTER_TO_ARMOR = 0.210;` | 车心到装甲板中心距离 0.210 m（题目给定，代码内固定） |
| 118 | `const cv::Scalar MAIN_COLOR(0, 255, 0);` | 主装甲板颜色：绿色（OpenCV BGR：`B=0,G=255,R=0`） |
| 119 | `const cv::Scalar OTHER_COLOR(0, 255, 255);` | 其余三块颜色：黄色（BGR：`B=0,G=255,R=255`） |
| 120 | `const int thickness = 2;` | 多边形线宽 2（README 约定，不参数化） |

### 9. 主循环（122–177 行）

| 行 | 代码 | 说明 |
| --- | --- | --- |
| 122 | `cv::Mat img;` | 循环外复用的帧缓冲 |
| 123 | `while (!exiter.exit()) {` | 未收到 Ctrl+C 就继续 |
| 124 | `auto frame_start = std::chrono::steady_clock::now();` | 记录本帧开始时间，后面算需要 sleep 多久 |
| 126 | `if (!read_frame(img)) {` | 读帧失败 |
| 127 | `if (!use_video) continue;` | 相机失败：直接重试下一轮 |
| 128 | `if (!video_loop) break;` | 视频播完且不循环 → 退出循环 |
| 129 | `video.set(cv::CAP_PROP_POS_FRAMES, 0);` | 循环模式：跳回第 0 帧 |
| 130 | `continue;` | 重新读下一帧（此时重读的是第 0 帧） |
| 131 | `}` | 结束读帧失败分支 |
| 133 | `auto armors = detector.detect(img);` | 检测当前帧，返回 `std::list<Armor>` 候选（可能为空） |
| 134 | `if (!armors.empty()) {` | 有候选才处理 |
| 136–140 | `auto best = std::max_element(armors.begin(), armors.end(), [](const Armor & a, const Armor & b) { return a.confidence < b.confidence; });` | 按 `confidence` 找最大者，`best` 是指向该元素的迭代器（**主装甲板**） |
| 142 | `solver.solve(*best);` | 对主装甲板做 PnP 解算，写入位姿 |
| 143 | `if (best->xyz_in_camera[2] > 0) {` | 只处理相机前方（z>0）的有效解；解算失败时 solver 会写全 0，这里自然跳过 |
| 145 | `auto main_points = solver.project_armor(*best);` | 把主装甲板 3D 模型投影回 4 个像素角点 |
| 146 | `tools::draw_points(img, main_points, MAIN_COLOR, thickness);` | 在图上画绿色多边形（主装甲板标识） |
| 151 | `const auto & xyz = best->xyz_in_camera;` | 主装甲板中心位置（引用，省拷贝） |
| 152 | `const auto & R_armor2camera = best->ypr_in_camera;` | 主装甲板旋转矩阵（列 0=法线指向车体内部，列 2=竖直轴） |
| 153 | `Eigen::Vector3d center = xyz + VEHICLE_CENTER_TO_ARMOR * R_armor2camera.col(0);` | 车体中心 `C = xyz + 0.210 × 法线`：法线指向车体内部，所以往里走 0.210m 到车心 |
| 154 | `Eigen::Vector3d to_main = xyz - center;` | 车心 → 主装甲板中心的向量（长度 0.210m） |
| 155 | `Eigen::Vector3d up = R_armor2camera.col(2).normalized();` | 车体竖直轴（单位化，`AngleAxis` 需要单位轴） |
| 157 | `for (int i = 1; i < 4; i++) {` | 依次取旋转 90°、180°、270° 的三块 |
| 158 | `double angle = i * CV_PI / 2;` | 弧度角：i=1→π/2，2→π，3→3π/2 |
| 159 | `Eigen::Matrix3d R_rot = Eigen::AngleAxisd(angle, up).toRotationMatrix();` | 绕车体竖直轴 `up` 转 `angle` 的旋转矩阵（罗德里格斯公式封装） |
| 160 | `Eigen::Vector3d other_xyz = center + R_rot * to_main;` | 那块装甲板的中心 = 车心 + 旋转后的偏移向量 |
| 161 | `if (other_xyz[2] <= 0) continue;` | 落在相机后方的不画 |
| 162 | `Eigen::Matrix3d other_R = R_rot * R_armor2camera;` | 那块装甲板的姿态 = 随车体一起旋转后的姿态 |
| 163 | `auto other_points = solver.project_armor(other_xyz, other_R);` | 投影成 4 个像素角点（调用 solver 的第二个重载） |
| 164 | `tools::draw_points(img, other_points, OTHER_COLOR, thickness);` | 画黄色多边形（其余三块） |
| 165–167 | `}` ×3 | 结束 for / if(z>0) / if(!empty) |
| 169 | `cv::imshow("auto_aim", img);` | 在窗口 `auto_aim` 显示本帧 |
| 170 | `int key = cv::waitKey(1);` | 处理窗口事件最多 1ms，返回按键值（没按是 -1）；也起到让窗口刷新的作用 |
| 171 | `if (key == 27 || key == 'q' || key == 'Q') break;` | Esc（ASCII 27）或 q/Q 退出主循环 |
| 173–176 | `if (use_video) { auto elapsed = now() - frame_start; std::this_thread::sleep_for(frame_period - elapsed); }` | 视频模式：本帧已花 `elapsed`，再补睡到 `frame_period`，保证按 fps 匀速播放；若已超时 `frame_period - elapsed` 为负，sleep 立刻返回 |
| 177 | `}` | 主循环结束 |
| 179 | `cv::destroyAllWindows();` | 关闭所有 OpenCV 窗口，释放资源 |
| 181 | `return 0;` | 正常退出 |

---

## 三、把两段代码串起来看：一帧图像的生命周期

```text
1) main 读入一帧 img（视频或海康相机）
2) detector.detect(img) → 候选 armors
3) std::max_element 选 confidence 最大的 best
4) solver.solve(*best)：
      solvePnP(IPPE) → rvec,tvec → Rodrigues → R
      best->xyz_in_camera = tvec, best->ypr_in_camera = R
5) solver.project_armor(*best) → 主装甲板四角点 → 涂绿色
6) center = xyz + 0.210*R.col(0)；to_main = xyz - center；up = R.col(2)
   for i=1..3：R_rot = AngleAxis(i*90°, up) → other_xyz = center + R_rot*to_main
               other_R = R_rot*R → solver.project_armor(other_xyz, other_R) → 涂黄色
7) imshow → waitKey；视频模式再 sleep 补足帧间隔
```

## 四、想改什么时改哪里

| 想改 | 改哪里 |
| --- | --- |
| 换相机内参 / 换相机 | `configs/auto_aim.yaml` 的 `camera_matrix` / `distort_coeffs` |
| 改敌方颜色 / 二值化阈值 / 几何阈值 | `configs/auto_aim.yaml` 对应检测参数（不算改代码） |
| 换视频 / 开关循环 / 播放帧率 | `configs/auto_aim.yaml` 的 `video_path` / `video_loop` / `video_playback_fps` |
| 改主装甲板/三块颜色或线宽 | `main.cpp` 118–120 行（README 约定为绿色/黄色/线宽 2，一般不要改） |
| 改装甲板尺寸或车心距 | `solver.cpp` 20–21 行；`main.cpp` 116 行（题目写死，非必要不要改） |
| 换 PnP 算法 | `solver.cpp` 50 行的 `SOLVEPNP_IPPE`（如 `SOLVEPNP_ITERATIVE`，一般 IPPE 更稳） |
| 改选哪块做「主装甲板」 | `main.cpp` 136–140 行（现阶段是置信度最大） |
| 加文字标注/中心点 | `main.cpp` 145–165 之间，可用 `tools::draw_text` / `tools::draw_point` |