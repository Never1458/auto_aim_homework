# auto_aim_homework 代码说明与设计思路

> 本文说明仓库「每个文件/每段代码有什么用、怎么用」，以及本次实现的 `solver.cpp` + `main.cpp` 的设计思路与数据流，
> 可直接作为「项目结构与数据流梳理」学习报告的素材。

---

## 1. 这个项目在做什么

大作业「视觉方向」：**蓝色步兵视角下识别红色步兵的装甲板**，并完成两件事：

1. 标出红色步兵车体上的 **四块装甲板** 的位置；
2. **被识别到的主装甲板**（当前正对镜头、由 detector 检出并解算出的那块）的标识 **不得与其他三块相同**。

题目给出的几何信息（代码内固定值，不参数化）：

| 量 | 数值 | 用途 |
| --- | --- | --- |
| 装甲板宽（两灯条中心连线） | 133 mm（0.133 m） | PnP 3D 模型 |
| 装甲板高（灯条方向） | 57 mm（0.057 m） | PnP 3D 模型 |
| 车体中心到装甲板中心距离 | 210 mm（0.210 m） | 由主装甲板推出车心与其他三块 |

实现约定（与仓库 README 一致）：

- 解算器 `Solver`：`tasks/auto_aim/solver.cpp`
- 主程序 `main`：`src/main.cpp`（生成可执行文件 `standard`）
- `CMakeLists.txt`：把 `standard` 可执行目标加回来
- 其余仓库代码（detector、classifier、io、tools、tests、configs 等）**保持原样，未做改动**

---

## 2. 目录结构与文件用途

```text
auto_aim_homework/
├── CMakeLists.txt              # 顶层构建脚本（已加回 standard 目标）
├── README.md                   # 题目说明、编译/运行/调参/排查指南
├── DESIGN.md                   # 本文
├── configs/
│   └── auto_aim.yaml           # 唯一参数文件：颜色、输入源、检测参数、相机内参、海康相机参数
├── src/
│   └── main.cpp                # 【作业实现】主程序：读帧 → 识别 → 解算 → 画四块装甲板 → 显示
├── tasks/auto_aim/
│   ├── armor.hpp / armor.cpp   # 数据结构：Lightbar（灯条）、Armor（装甲板），几何属性计算
│   ├── detector.hpp / .cpp     # 传统识别器：二值化 → 灯条 → 配对 → 编号识别 → 去重
│   ├── classifier.hpp / .cpp   # ONNX 编号识别（tiny_resnet）
│   └── solver.hpp / .cpp       # 【作业实现】3D 建模 + PnP 解算 + 重投影
├── io/
│   ├── camera.hpp / camera.cpp # 相机抽象层：按 yaml 的 camera_name 构造海康相机
│   ├── CMakeLists.txt          # 编译 io 静态库，链接海康 SDK（libMvCameraControl.so）+ libusb
│   └── hikrobot/               # 海康相机驱动封装（SDK 头文件、.so、hikrobot.cpp）
├── tools/
│   ├── exiter.hpp / .cpp       # 全局退出标志（捕获 Ctrl+C / SIGINT）
│   ├── img_tools.hpp / .cpp    # 画点、画多边形、写文字
│   ├── logger.hpp / .cpp       # spdlog 日志：控制台 + logs/时间戳.log
│   ├── yaml.hpp                # YAML 读取工具：load()、read<T>()
│   ├── plotter.hpp / .cpp      # UDP 发送 JSON 曲线数据（原工程调试用，本作业主程序未用）
│   └── thread_safe_queue.hpp   # 线程安全阻塞队列（海康采集线程/主线程之间传帧）
├── tests/
│   └── smoke_test.cpp          # 冒烟测试：跑完整个视频，统计检出帧数与 PnP 解算帧数
└── assets/
    ├── tiny_resnet.onnx        # 编号识别模型（9 类：one~five/sentry/outpost/base/not_armor）
    └── demo/demo.avi           # 离线调试视频（687 帧）
```

---

## 3. 依赖、编译与运行

依赖（Linux / 实验室环境）：OpenCV、Eigen3、fmt、spdlog、yaml-cpp、nlohmann-json，以及海康 SDK 运行所需的 `libusb-1.0`。

```bash
# 编译（在仓库根目录）
cmake -B build
make -C build -j$(nproc)

# 真机运行（默认 source_type: hikrobot，需海康相机）
./build/standard

# 离线视频调试：把 configs/auto_aim.yaml 的 source_type 改成 "video"
./build/standard configs/auto_aim.yaml

# 冒烟测试：跑完整个视频并输出统计
./build/smoke_test
```

运行后窗口标题为 `auto_aim`：

- **绿色** 多边形 = 识别到的主装甲板（`solver.project_armor` 把 3D 模型投影回图像）
- **黄色** 多边形 = 由主装甲板外推出的其余三块装甲板
- `Esc` 或 `q`/`Q` 退出窗口（`Ctrl+C` 也会让主循环退出）

> 注意：本机（Windows）没有 C++/OpenCV 工具链，代码在实验室 Linux 机器上编译运行；
> 调试与最终验收按题目要求在实验室进行。

---

## 4. 参数文件 `configs/auto_aim.yaml` 速查

| 参数 | 说明 |
| --- | --- |
| `enemy_color` | 敌方装甲板颜色：`"red"` / `"blue"`。**我方蓝色步兵识别红色步兵时必须是 `"red"`**；不带前缀的 demo 视频里是蓝色装甲板，所以默认是 `"blue"` |
| `source_type` | 输入源：`"hikrobot"` 海康相机 / `"video"` 离线视频 |
| `video_path` | 离线视频路径（相对仓库根目录） |
| `video_playback_fps` | 离线视频播放帧率，`0` = 用视频自带帧率 |
| `video_loop` | 离线视频播完是否循环；`false` 播完退出 |
| `camera_name` / `exposure_ms` / `gain` / `vid_pid` | 海康相机参数（曝光单位 ms，代码内乘 1000 变 µs；vide:pid 用于枚举设备与 USB 复位） |
| `threshold` | 二值化亮度阈值：灯条过曝时调高（如 250），画面偏暗时调低 |
| `max_angle_error` | 灯条偏离竖直方向的最大角度误差（度） |
| `min_lightbar_ratio` / `max_lightbar_ratio` | 灯条长宽比上下限 |
| `min_lightbar_length` | 灯条最小像素长度（远/低分辨率可调小到 4~6） |
| `min_armor_ratio` / `max_armor_ratio` | 装甲板宽长比（两灯条距离 / 长灯条长度）上下限 |
| `max_side_ratio` | 两条灯条长度之比上限 |
| `max_rectangular_error` | 灯条与两灯条中点连线夹角偏离 90° 的最大值（度） |
| `min_confidence` | 编号识别置信度阈值 |
| `classify_model` | ONNX 模型路径 |
| `camera_matrix` / `distort_coeffs` | 相机内参矩阵（行优先 9 个数）与畸变系数（5 个数）；不提供相机内参时需现场标定后替换 |

---

## 5. 数据流总览

```text
                ┌───────────────────────────────┐
  海康相机 ────▶│ io::Camera (hikrobot)          │──┐
                │  采集线程 → 队列(容量1) → read() │  │
                └───────────────────────────────┘  │  cv::Mat 图像帧
                ┌───────────────────────────────┐  │
  demo.avi  ───▶│ cv::VideoCapture               │──┤
                └───────────────────────────────┘  ▼
                                            ┌──────────────────────────────┐
                                            │ src/main.cpp 主循环           │
                                            │ read_frame() 统一读帧          │
                                            └──────────────┬───────────────┘
                                                           │ bgr_img
                                                           ▼
                     ┌─────────────────────────────────────────────────────┐
                     │ Detector::detect(img) → std::list<Armor>            │
                     │ ① 灰度 → ② 阈值二值化 → ③ 轮廓 → ④ Lightbar 几何+颜色 │
                     │ ⑤ 灯条两两配对 → Armor 几何过滤                      │
                     │ ⑥ 裁剪 pattern → Classifier::classify (ONNX softmax) │
                     │ ⑦ 编号/置信度过滤 → ⑧ 共用灯条去重                    │
                     └───────────────────────────┬─────────────────────────┘
                                                 │ 选 confidence 最大的 Armor
                                                 ▼
                     ┌─────────────────────────────────────────────────────┐
                     │ Solver::solve(armor)  【实现】                       │
                     │ solvePnP(SOLVEPNP_IPPE)                             │
                     │   → armor.xyz_in_camera   (装甲板中心，相机系，m)      │
                     │   → armor.ypr_in_camera   (3×3 旋转矩阵：x法线/y/z)   │
                     └───────────────────────────┬─────────────────────────┘
                                                 │ xyz[2] > 0
              ┌──────────────────────────────────┴──────────────────────────────────┐
              ▼                                                                     ▼
  Solver::project_armor(主装甲板)                  以主装甲板为基准外推其余三块：
  projectPoints → 4 角点 → 绿色                              车心 C = xyz + 0.210·R·e_x
                                                            绕车体竖直轴旋转 90/180/270°
                                                            → 黄色多边形
              └──────────────────────────────────┬──────────────────────────────────┘
                                                 ▼
                                    cv::imshow → cv::waitKey(1)
                                    Esc / q / Q → 退出
```

上报/外发数据说明（按仓库实际）：

- 识别结果只通过 OpenCV 窗口显示，**不写文件、不发串口/UDP**；
- `tools::Plotter`（UDP 127.0.0.1:9870 发 JSON）存在于工具库中，但本作业主程序未使用；
- `Detector` 会把「编号正确但置信度不足」的 pattern 保存到 `patterns/`（仓库 `.gitignore` 已忽略），用于后续分类器迭代；
- `tools::logger` 输出到终端与 `logs/时间戳.log`。

---

## 6. 各模块逐文件说明

### 6.1 `tasks/auto_aim/armor.hpp / armor.cpp` — 数据模型

- `enum Color { red, blue, extinguish, purple }` 与 `COLORS` 字符串表。
- `enum ArmorName { one, two, three, four, five, sentry, outpost, base, not_armor }`：编号识别分类（9 类），与 `ARMOR_NAMES` 对应。
- `Lightbar`：一根灯条。
  - 由 `cv::RotatedRect` 构造：把最小外接矩形的 4 个角点按 y 排序，取上面两点的中点 `top`、下面两点的中点 `bottom`；
  - `top2bottom = bottom - top`（方向向量）；`length` = 灯条像素长度；`width` = 灯条宽度；`angle = atan2(top2bottom.y, top2bottom.x)`；`angle_error = |angle - π/2|`（灯条应接近竖直）；`ratio = length / width`。
  - `points` 放着 `top`、`bottom` 两个点。
- `Armor`：由左、右两根灯条构造的装甲板候选。
  - `center` = 两灯条中心连线的中点（注意不是装甲板实际几何中心）；
  - `points` 顺序固定为 **`left.top → right.top → right.bottom → left.bottom`**（后面 PnP 与投影都依赖这个顺序）；
  - `ratio = 两灯条中心距离 / 较长灯条长度`；`side_ratio = 长灯条 / 短灯条`；
  - `rectangular_error`：两灯条方向与中点连线垂直度的最大偏差（`roll = atan2(right.center - left.center)`）；
  - 结果字段：`name`（编号）、`pattern`（裁剪出的装甲板图案）、`confidence`、`duplicated`；
  - PnP 输出字段：`xyz_in_camera`（装甲板中心在相机系下的位置，m）、`ypr_in_camera`（相机系下旋转矩阵，**列向量依次为 x=法线、y=水平、z=竖直向上**；名字叫 ypr 但存的是 3×3 旋转矩阵）。

### 6.2 `tasks/auto_aim/detector.cpp` — 传统装甲板识别

构造函数读 yaml：`enemy_color`（转 enum，非法值报错并回退 blue）、`threshold`、角度类参数（度 → 弧度，除以 57.3）、灯条/装甲板几何阈值、`min_confidence`；创建 `patterns/` 目录。

`detect(bgr_img)` 流程：

1. `cv::cvtColor` 转灰度；
2. `cv::threshold(gray, binary, threshold_, 255, THRESH_BINARY)`：亮度高于阈值 → 255；
3. `findContours(RETR_EXTERNAL, CHAIN_APPROX_NONE)`：只取外轮廓；
4. 每个轮廓 → `minAreaRect` → `Lightbar`，`check_geometry`：
   - 倾角误差 < `max_angle_error`、长宽比在 `(min,max)` 内、长度 > `min_lightbar_length`；
   - `get_color`：沿轮廓点累加红/蓝通道（`bgr_img[pt][2]` 红、`[pt][0]` 蓝），蓝多则 blue，否则 red；只保留 `enemy_color_` 的灯条；
5. 灯条按 `center.x` 从左到右排序；
6. 双层循环两两配对：同色 → `Armor(left,right)` → `check_geometry`（`ratio`、`side_ratio`、`rectangular_error` 阈值）→ `get_pattern` → `classifier_.classify` → `check_name`（`name != not_armor && confidence > min_confidence`；编号对但置信度不足会 `save()` 存图到 `patterns/`；编号为 five 时打 debug 日志）；
7. 去重：共用同一左/右灯条时保留 `pattern` 面积小的；左右灯条首尾相接（`armor1.left == armor2.right` 等）时保留 `confidence` 大的，另一个标记 `duplicated` 并删除。

`get_pattern`：把两灯条沿 `top2bottom` 方向各向外延长 `1.125` 倍（`1.125 = 0.5×126mm / 56mm`，经验值），取左上/右下包络矩形并裁剪到图像内，得到 BGR 图案。

`get_center_norm`：中心点除以图像宽高得到归一化坐标（供原工程下游跟踪用，本作业主程序未用）。

### 6.3 `tasks/auto_aim/classifier.cpp` — 编号识别（ONNX）

- 构造：`cv::dnn::readNetFromONNX(classify_model)` 加载 `assets/tiny_resnet.onnx`。
- `classify(armor)`：
  - `pattern` 转灰度；建 32×32 黑色画布；按 `min(32/宽, 32/高)` 等比缩放后贴到画布左上角；
  - `blobFromImage(canvas, 1/255.0)` → `net_.setInput(blob)` → `forward()`；
  - 对 9 维输出做 softmax；`minMaxLoc` 取最大概率与下标；
  - `armor.confidence = 最大概率`，`armor.name = static_cast<ArmorName>(label_id)`。

### 6.4 `tasks/auto_aim/solver.cpp` — 【本次实现】装甲板 3D 建模 + PnP 解算

**局部坐标系**（`solver.hpp` 约定）：

- `x` = 法线（**指向车体内部**，即从镜头看进装甲板的方向，与 `SOLVEPNP_IPPE` 按角点顺序解出的方向一致）
- `y` = 水平（从镜头看，装甲板左侧为 +y）
- `z` = 竖直向上

**3D 模型** `object_points_`（4 个角点，顺序与 `Armor::points` 一一对应）：

```text
object_points_ = [
  {0, +0.133/2, +0.057/2},   // left.top
  {0, -0.133/2, +0.057/2},   // right.top
  {0, -0.133/2, -0.057/2},   // right.bottom
  {0, +0.133/2, -0.057/2},   // left.bottom
]
```

**构造函数**：从 yaml 读取 `camera_matrix`（9 个数 → 3×3 CV_64F）与 `distort_coeffs`（→ 1×5 CV_64F）。

**`solve(Armor & armor)`**：

```cpp
cv::solvePnP(object_points_, armor.points, camera_matrix_, distort_coeffs_,
             rvec, tvec, false, cv::SOLVEPNP_IPPE);
armor.xyz_in_camera = tvec;                 // Eigen::Vector3d，装甲板中心在相机系下（m）
cv::Rodrigues(rvec, rmat);
cv::cv2eigen(rmat, armor.ypr_in_camera);    // Eigen::Matrix3d，列 = 装甲板 x/y/z 轴在相机系下的方向
```

- 平面目标用 `SOLVEPNP_IPPE`（对小装甲板较稳）；
- 失败时写 `xyz = 0`、`ypr = 单位阵` 作为无效标记（`main` 用 `xyz[2] > 0` 跳过无效解）。

**`project_armor(...)`**（两个重载）：

- `project_armor(Armor)` 直接转发到 `project_armor(armor.xyz_in_camera, armor.ypr_in_camera)`；
- 重载：旋转矩阵 `eigen2cv` → `Rodrigues` 得 rvec；`tvec = xyz`；对 `object_points_` 调 `cv::projectPoints(..., camera_matrix_, distort_coeffs_)`，返回 4 个 `cv::Point2f` 像素角点。

### 6.5 `src/main.cpp` — 【本次实现】主程序 `standard`

1. 解析命令行（位置参数 `@config-path`，默认 `configs/auto_aim.yaml`），`tools::Exiter exiter`，`tools::load(config_path)`。
2. 读取 `source_type`、`video_path`、`video_playback_fps`、`video_loop`。
3. 构造 `auto_aim::Detector detector(config_path)` 与 `auto_aim::Solver solver(config_path)`。
4. 输入源：
   - `"hikrobot"` → `std::make_unique<io::Camera>(config_path)`（异常时打日志返回 1）；
   - `"video"` → `cv::VideoCapture video(video_path)`，打开失败打日志返回 1；
   - 其他值 → 日志报错返回 1。
5. `read_frame` lambda 统一读帧：视频 `video.read(img)`；相机 `camera->read(img, timestamp)` 并返回 `!img.empty()`。
6. 视频限速：`playback_fps = video_playback_fps`，为 0 时取 `video.get(CAP_PROP_FPS)`（拿不到用 30），每帧按 `1/fps` 补齐睡眠；`video_loop` 为 false 时播完 `break`，为 true 时把 `CAP_PROP_POS_FRAMES` 置 0 继续。
7. 主循环：
   - `detector.detect(img)` 得到候选列表；
   - 空则跳到显示；非空用 `std::max_element` 按 `confidence` 选**主装甲板**；
   - `solver.solve(*best)`；仅当 `xyz[2] > 0` 时绘制；
   - **主装甲板**：`solver.project_armor(*best)` → 4 角点 → `tools::draw_points(..., 绿色 (0,255,0), 2)`；
   - **其余三块**（推导公式，见下节）→ `solver.project_armor(other_xyz, other_R)` → 黄色 `(0,255,255)`，线宽 2；
   - `cv::imshow("auto_aim", img)` → `cv::waitKey(1)`；`Esc`(27)/`q`/`Q` 退出；
   - `tools::Exiter` 保证 `Ctrl+C` 也能退出；退出后 `cv::destroyAllWindows()`。

### 6.6 `io/` — 相机输入

- `camera.hpp/.cpp`：抽象基类 `CameraBase::read(img, timestamp)`；`Camera` 读 yaml 的 `camera_name`、`exposure_ms`（hikrobot 还读 `gain`、`vid_pid`）并 `make_unique<HikRobot>(exposure_ms, gain, vid_pid)`；`read` 转发给内部实现。
- `hikrobot/hikrobot.cpp`：
  - `HikRobot` 构造：`exposure_us_ = exposure_ms * 1e3`；起守护线程：`capture_start()` 后每 100ms 检查 `capturing_`，掉线则 `capture_stop()` → `reset_usb()`（libusb 按 vid/pid 打开并 reset）→ 重新 `capture_start()`。
  - `capture_start()`：`MV_CC_EnumDevices(MV_USB_DEVICE)` 枚举；无设备日志 `Not found camera!`；`CreateHandle` → `OpenDevice`；`BalanceWhiteAuto=CONTINUOUS`、`ExposureAuto=OFF`、`GainAuto=OFF`，写入 `ExposureTime`、`Gain`；`MV_CC_SetFrameRate(handle_, 150)`；`StartGrabbing`；起采集线程：
    - 循环 `MV_CC_GetImageBuffer`（100ms 超时）；拿 `steady_clock::now()` 作时间戳；`cv::Mat` 包住原始 buffer；按 `stFrameInfo.enPixelType` 用 `cvtColor` 把 Bayer 转成 RGB（支持 BayerGR/RG/GB/BG 8 四种）；`queue_.push({img, timestamp})`；`MV_CC_FreeImageBuffer`。
    - `capturing_` 标志在采集线程开始/结束时置位/复位，守护线程据此判断是否需要重启采集。
  - `read(img, timestamp)`：`queue_.pop(data)` 阻塞取最新一帧（队列容量 1；队满时默认丢弃新帧，因为 `full_handler_` 为空）。
  - `reset_usb` 用 libusb 按 `vid:pid` 复位 USB 设备（所以 yaml 里的 `vid_pid` 要匹配相机）。

### 6.7 `tools/` — 通用工具

- `exiter`：全局 `exit_` 标志 + `SIGINT` 信号处理；单例约束（重复构造抛异常）；主循环 `while (!exiter.exit())`。
- `img_tools`：`draw_point`（实心圆点）、`draw_points`（`drawContours` 画多边形，接受 `vector<Point>` 或 `vector<Point2f>`）、`draw_text`（`putText`）。
- `logger`：spdlog 单例；同时输出到终端彩色 sink 和 `logs/<时间>.log` 文件，debug 级别，info 立即 flush；首次调用自动初始化。
- `yaml.hpp`：`tools::load(path)`（读 yaml，失败打日志并 exit(1)）、`tools::read<T>(yaml, key)`（缺 key 报错退出）。
- `plotter`：UDP socket 向 `127.0.0.1:9870` 发 JSON 字符串，用于原工程调参曲线；本作业未使用（且依赖 POSIX 头文件，在 Windows 上无法编译）。
- `thread_safe_queue.hpp`：带互斥量 + 条件变量的阻塞队列模板；`push`（满时按策略弹出或回调并丢弃）、`pop`（空则等待）、`front/back/empty/clear`。海康相机用它做「采集线程 → 主线程」的容量 1 缓冲。

### 6.8 `tests/smoke_test.cpp` — 冒烟测试

读 yaml 的 `video_path` → `Detector`、`Solver` 构造 → `cv::VideoCapture` 逐帧 `detect`；有候选时按 `confidence` 取最大一块 `solve`，`xyz[2] > 0` 记为解算成功；最后日志输出格式：

```text
smoke_test: total {总帧数} frames, detected {检出帧数} frames, pnp solved {解算成功帧数} frames
```

（`detected_frames > 0` 时进程返回 0。用 demo 视频 + `enemy_color: "blue"` 时按阈值不同约 250~300 帧；本机 Python 复刻在 threshold=100 下为 total 687 / detected 247 / solved 247。）

### 6.9 构建脚本

- 顶层 `CMakeLists.txt`：
  - `find_package` OpenCV / fmt / Eigen3 / spdlog / yaml-cpp / nlohmann_json；C++17；
  - `auto_aim` 对象库（armor/classifier/detector/solver）；`tools` 对象库（exiter/img_tools/logger/plotter）；
  - `add_subdirectory(io)`（静态库 `io`，链接 `MvCameraControl`、`usb-1.0`、`yaml-cpp`，按架构选 `lib/amd64` 或 `lib/arm64`）；
  - `standard` 可执行文件（`src/main.cpp`，链接 OpenCV、fmt、yaml-cpp、spdlog、auto_aim、tools、io）——**本次加回**；
  - `smoke_test` 可执行文件（不链接 io，因此不需要相机也能跑视频）。
- `io/CMakeLists.txt`：按 `CMAKE_SYSTEM_PROCESSOR` 选 `hikrobot/lib/amd64` 或 `arm64`。

---

## 7. 核心实现思路（本次写的代码）

### 7.1 解算器：从 2D 角点到相机系位姿

1. **3D 模型**：装甲板是一个 `0.133 m × 0.057 m` 的平面矩形，放在 `x = 0` 平面内；角点顺序与 `Armor::points`（左灯条上端、右灯条上端、右灯条下端、左灯条下端）严格对应。
2. **PnP**：调用 `cv::solvePnP(..., SOLVEPNP_IPPE)` 求旋转向量 `rvec` 与平移向量 `tvec`（装甲板中心在相机系下坐标）。
3. **旋转**：`cv::Rodrigues(rvec)` → 旋转矩阵 `R`（`Eigen::Matrix3d`），其列向量含义：
   - `R.col(0)` = 装甲板法线，**指向车体内部**（实物装甲板面朝外，法线朝里）；
   - `R.col(1)` = 装甲板水平轴；
   - `R.col(2)` = 装甲板竖直轴（向上）。
4. **重投影**：`project_armor(xyz, R)` 把旋转矩阵 → rvec，与 `xyz` → tvec 一起交给 `cv::projectPoints`（带畸变系数），得到 4 个像素角点。

### 7.2 主程序：由一块主装甲板推出整车的四块

已知主装甲板中心在相机系的位置 `t = xyz`、姿态 `R`，以及固定距离 `d = 0.210 m`：

1. **车体中心**（车心到装甲板的连线沿法线方向，装甲板在车心朝外一侧）：
   ```
   C = t + d * R.col(0)
   ```
   （因为 `R.col(0)` 指向车体内部，所以从装甲板中心往里走 `d` 即到车心）
2. **主装甲板相对车心的偏移**：
   ```
   d0 = t - C = -d * R.col(0)
   ```
3. **绕车体竖直轴旋转**：车体竖直轴取装甲板的竖直轴 `u = R.col(2)`（归一化）：
   ```
   对 k = 1,2,3：
     θ_k = k * 90°
     R_rot = AngleAxis(θ_k, u)
     其余装甲板中心:  t_k = C + R_rot * d0
     其余装甲板姿态:  R_k = R_rot * R
   ```
4. **可见性**：`t_k[2] <= 0`（相机后方）时不画；其余用 `Solver::project_armor(t_k, R_k)` 投影成多边形。
5. **标识区分**：主装甲板（检出的那块）画 **绿色**；其余三块画 **黄色**；线宽统一为 2（满足「被识别主装甲板标识不得同于其他装甲板」，也符合 README 约定）。

```text
俯视示意（相机在下方，主装甲板正对镜头）：

                 ┌── 180°（背后）──┐
                 │                 │
   270°(左) ───  C = 车心           ─── 90°(右)
                 │                 │
                 └─── 0°（主，正对镜头）─┘
                        ▲
                        │  d = 0.210 m
                        ▼
                       相机
```

### 7.3 为什么 `R.col(0)` 指向车体内部

当装甲板正面朝向相机时，图像中「左灯条上端」对应局部点 `(0, +W/2, +H/2)`。在相机系（x 向右、y 向下、z 向前）中，这要求 `y_armor` 指向图像左（-x_cam）、`z_armor` 指向图像上（-y_cam）；由右手系 `x = y × z` 得 `x_armor` 指向相机前方（+z_cam），即从镜头看进装甲板内部。所以公式中「沿 +x 加 0.210 m」就是走向车心，符号正确。

### 7.4 主循环与输入源封装

- 用 `use_video` 布尔值 + lambda `read_frame` 把「海康相机」和「离线视频」统一成同一套 `cv::Mat` 读帧接口，主循环不用关心来源；
- 视频用 `steady_clock` 计时 `sleep_for(1/fps - 耗时)`，保证按原始帧率播放而不是瞬间跑完；
- 相机读帧失败时 `continue`，视频读帧失败则按 `video_loop` 决定循环或退出。

---

## 8. 验证结果（Python 复刻验证）

本机无法编译 C++，用 Python + OpenCV 复刻了同样的检测流程（阈值/几何过滤/ONNX 分类/去重）与完全相同的 PnP + 外推公式，在 `assets/demo/demo.avi` 上验证：

| 指标 | 结果 |
| --- | --- |
| 合成位姿往返（project → solvePnP）误差 | 旋转误差 ≈ 0，位置误差 < 0.001 m |
| 视频总帧数 | 687 |
| 检出帧数（enemy_color=blue, threshold=100） | 247 |
| PnP 解算成功帧数（z > 0） | 247 / 247 |
| 法线指向车体内部 | 247 / 247 一致 |
| 其余三块投影完全落在画面内的帧数（共 247 帧） | 90°: 236，180°: 224，270°: 228 |

可视化验证素材（Python 复刻版渲染，仅用于核对几何，不是编译产物）：

- `../auto_aim_homework_preview/demo_annotated.mp4`
- `../auto_aim_homework_preview/demo_contact_sheet.png`

> 注意：这是 Python 复刻的渲染结果；最终效果以实验室 Linux 编译出的 `./build/standard` 为准。

---

## 9. 实验室现场需要做的事

1. **编译**：`cmake -B build && make -C build -j$(nproc)`（Linux，依赖见 README）。
2. **离线视频先跑通**：`configs/auto_aim.yaml` 中 `source_type: "video"`，`./build/standard` 应弹出窗口看到绿色主装甲板 + 黄色其余三块；`./build/smoke_test` 查看检出/解算统计。
3. **真机海康相机**：
   - `source_type: "hikrobot"`；确认 `vid_pid` 匹配相机（当前 `"2bdf:0001"`）；
   - 调整 `exposure_ms` / `gain`（代码会关闭自动曝光/自动增益）；画面太暗/太亮再配合调 `threshold`；
   - 题目说**不提供相机内参**，现场标定后把内参矩阵和畸变系数填进 yaml 的 `camera_matrix` / `distort_coeffs`；
   - 识别**红色步兵**时 `enemy_color` 改为 `"red"`（demo 视频是蓝甲才默认 `"blue"`）。
4. **现场调试**：识别不到先查 `enemy_color`、`threshold`、`min_lightbar_length`（远距离可调小到 4~6）。
5. **提交**：按题目要求把改好的代码推到自己的 GitHub 仓库并在提交时附链接，同时把项目结构与数据流同步到学习报告（本文第 2、5、6 节可直接参考）。

---

## 10. 常见问题速查

| 现象 | 排查 |
| --- | --- |
| 识别不到任何装甲板 | `enemy_color` 是否反了；`threshold` 是否过高/过低；`min_lightbar_length` 是否大于远处灯条像素长度；画面是否过暗/过曝 |
| 解算出来是 0 帧 | solver 是否已实现；`xyz[2] <= 0` 表示无效；检查相机内参是否合理 |
| 视频几秒就播完 | 检查 `video_playback_fps`（0 = 原帧率）、`video_loop` |
| 海康相机打不开 | 查日志 `Not found camera!` / `MV_CC_OpenDevice failed`；核对 `vid_pid`；Linux 下检查 USB 权限 / `usermod -aG video $USER`；关闭占用相机的 MVS 等程序 |
| 找不到/打不开模型 | `classify_model: "assets/tiny_resnet.onnx"` 用相对仓库根目录的路径；从仓库根目录运行 |
| 编译报错 `libusb-1.0` / `MvCameraControl` | 装 `libusb-1.0-0-dev`；确认 `io/hikrobot/lib/<架构>` 与 `CMakeLists.txt` 架构分支匹配 |
| patterns/ 里出现很多图 | detector 会把编号对但置信度不足的 pattern 存下来，属正常行为，`.gitignore` 已忽略 |