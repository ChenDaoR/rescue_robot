# YOLO11 C++ 部署代码分析 & ROS Noetic 集成方案

> 分析对象：`rknn_model_zoo/project/rescue1/yolo11_example/cpp/`
> 目标：在 LubanCat 4（RK3588S，Ubuntu 20.04 + ROS Noetic）上部署，并接入 ROS 节点
> 日期：2026-11-26

---

## 摘要

1. **代码结构非常干净**：初始化、推理、后处理三块职责分明，`main.cc` 只负责"读图→调推理→画框"。
   要接 ROS，**核心三个文件（`yolo11.cc` / `postprocess.cc` / 头文件）可以原样复用，不需要改一行**，替换掉 `main.cc` 即可。
2. **必须改的配置有 3 处**：类别数（80→4）、标签文件路径、每帧打印。都属于配置层面，不涉及算法。
3. **板端环境已具备 ROS Noetic**，但有三处现实约束：`cv_bridge` 在板上无法导入、无摄像头设备、无 `vision_msgs`。方案里已给出规避方式，且规避后反而更快。
4. 预计工作量为：新增一个节点源文件 + 包配置 + 自定义消息，核心推理代码 0 改动。

---

## 一、C++ 部署代码实现原理

### 1.1 文件职责

| 文件 | 行数 | 职责 | ROS 集成时 |
|---|---|---|---|
| `main.cc` | 132 | 读图 → 调推理 → 打印/画框/存图 | **替换**为 ROS 节点 |
| `rknpu2/yolo11.cc` | 249 | 模型初始化、单帧推理 | 原样复用 |
| `yolo11.h` | 60 | `rknn_app_context_t` 上下文定义 | 原样复用 |
| `postprocess.cc` | 696 | 9 输出解码、DFL、NMS、坐标反变换 | 复用（改两处常量） |
| `postprocess.h` | 36 | `OBJ_CLASS_NUM`、阈值、结果结构体 | 改 `OBJ_CLASS_NUM` |
| `rknpu2/yolo11_zero_copy.cc` | 329 | 零拷贝版本 | 可选，性能优化阶段用 |
| `CMakeLists.txt` | 107 | 产出两个可执行文件（普通版 + 零拷贝版） | 参考其链接设置 |

### 1.2 数据流总览

```
图像文件/ROS 消息
   │
   ▼
┌─────────────────────────────┐
│ convert_image_with_letterbox │  RGA 硬件缩放 + 114 灰边填充
│  → dst_img (640×640 RGB888)  │  记录 scale / x_pad / y_pad
└─────────────────────────────┘
   │  uint8 原始像素（不归一化）
   ▼
rknn_inputs_set  →  rknn_run  →  rknn_outputs_get
   │                              9 个输出（int8，未反量化）
   ▼
┌──────────────────────────────────────────────┐
│ post_process                                  │
│  ① 用 score_sum 分支做粗筛（纯 int8 比较）      │
│  ② 每类取最大分数 → 阈值过滤                    │
│  ③ DFL 解码框回归（只在候选点上反量化）          │
│  ④ 逐类 NMS                                   │
│  ⑤ 减去 letterbox 偏移、除以 scale → 原图坐标    │
└──────────────────────────────────────────────┘
   │
   ▼
object_detect_result_list（原图像素坐标 + 类别 + 置信度）
```

### 1.3 初始化阶段（`yolo11.cc:34-136`）

```
read_data_from_file(model_path)      // 把 .rknn 整个读入内存
        │
rknn_init(&ctx, model, len, ...)     // 交给 runtime
        │
rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM)     // 输入/输出个数（本模型 1 进 9 出）
rknn_query(ctx, RKNN_QUERY_INPUT_ATTR)     // 形状、格式、量化参数
rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR)    // 9 个输出的 zp/scale
```

关键产物写进 `rknn_app_context_t`（`yolo11.h:30-50`）：

| 字段 | 含义 |
|---|---|
| `rknn_ctx` | runtime 句柄 |
| `io_num` | 输入输出个数 |
| `input_attrs` / `output_attrs` | 每个张量的形状、`zp`、`scale`（后处理定点运算要用） |
| `is_quant` | 输出是否为 int8 非对称量化（`yolo11.cc:103`） |
| `model_width/height/channel` | 从输入 attr 推出，NCHW/NHWC 都兼容（`yolo11.cc:118-131`） |

> 对应文档：《RKNN Runtime C API》中 `rknn_init` / `rknn_query` 两节（本仓库 KB `05_runtime_c_api.md`）。

### 1.4 推理阶段（`yolo11.cc:158-249`）

五步：

1. **分配目标画布**（`:181-190`）：`model_width × model_height` 的 RGB888 buffer，每帧 `malloc`。
2. **letterbox**（`:193`）：`convert_image_with_letterbox(img, &dst_img, &letter_box, 114)`。
   - 优先走 RGA 硬件（`image_utils.c` 里 `imresize` + `imfill`），源图宽高不满足 4/16 对齐时回退 CPU；
   - 填充色 **114**，与训练/校准一致；
   - 同时回填 `letter_box.scale / x_pad / y_pad`，供后处理反算坐标。
3. **喂输入**（`:201-207`）：`inputs[0].type = RKNN_TENSOR_UINT8`、`fmt = NHWC`、`size = w*h*c`，直接给 `uint8` 原始像素。
   > 归一化（mean=0, std=255）在转换时已写进模型，这里**不要**再做除以 255。
4. **执行**（`:216`）：`rknn_run(ctx, nullptr)`。
5. **取输出**（`:225-230`）：`outputs[i].want_float = !is_quant`。
   > 量化模型这里给 `false`，拿到的是 **int8 tensor**，避免了 9 个输出（约 57 万个元素）的整张反量化——这是性能关键设计。

### 1.5 后处理原理（`postprocess.cc`）

模型是 RK 定制结构：**3 个分支 × 3 个输出 = 9 个张量**

```
分支 i (stride 8/16/32):
  box   [1, 64, H, W]   // 4 条边 × 16 个 DFL bin
  cls   [1, 4,  H, W]   // 已过 sigmoid 的类别分数
  sum   [1, 1,  H, W]   // 类别分数之和（加速粗筛用）
```

处理流程：

1. **粗筛**（`:455-460`）：先把置信度阈值量化成 int8，然后对每个格子比较 `score_sum`。
   一个比较就能排除绝大多数空网格，**不需要反量化**，这是 9 输出结构最大的收益。
2. **逐类取最大**：对通过粗筛的格子，在 4 个类别里找最大值，再与阈值比较。
3. **DFL 解码**（`compute_dfl`）：64 个通道按 `4 条边 × 16 个 bin` 分组，每组做 softmax 求期望，得到 4 个偏移量。
   只对**命中候选**的格子反量化 `4×dfl_len` 个数，成本可控。
4. **网格还原**（`:482-487`）：
   ```
   x1 = (-d0 + j + 0.5) * stride
   y1 = (-d1 + i + 0.5) * stride
   x2 = ( d2 + j + 0.5) * stride
   y2 = ( d3 + i + 0.5) * stride
   ```
5. **排序 + 逐类 NMS**（`:109-144`、`:147-178`）：先按分数整体排序（排序会同时置换索引数组），再对每个类别做 greedy NMS。
6. **坐标反变换**（`:639-650`）：
   ```
   x1 = (x1 - x_pad) / scale
   y1 = (y1 - y_pad) / scale
   ```
   并 clamp 到模型输入范围内。**输出结果直接就是原图像素坐标**，ROS 里可以直接用，不用再换算。

### 1.6 零拷贝变体（`rknpu2/yolo11_zero_copy.cc`）

与普通版的差异只有两处：

| 环节 | 普通版 | 零拷贝版 |
|---|---|---|
| 输入 | `malloc` 一块普通内存，`rknn_inputs_set` 时 runtime 再拷贝一次 | `rknn_create_mem` 申请 NPU 可见内存，RGA 直接写进去（`dst_img.fd = input_mems[0]->fd`），**省掉每帧 1.2 MB 拷贝** |
| 输出 | `rknn_outputs_get` 由 runtime 分配并拷贝 | `rknn_set_io_mem` 绑定输出内存，自己把 `NC1HWC2` 重排成 `NCHW` |

对 ROS 部署来说，零拷贝版更合适——图像从 ROS 消息来，本来就要过一次 RGA；用零拷贝可以少一次 CPU 拷贝。

### 1.7 与官方文档的对应关系

| 代码位置 | 对应文档 |
|---|---|
| `rknn_init` / `rknn_query` / `rknn_inputs_set` / `rknn_run` / `rknn_outputs_get` | 《RKNN Runtime C API》各接口章节 |
| `rknn_create_mem` / `rknn_set_io_mem` | 《RKNN Runtime C API》零拷贝 API；《SDK 开发指南》"零拷贝"一节 |
| letterbox 与后处理设计 | 《SDK 开发指南》2.3 模型评估 + model zoo yolo11 README |
| 交叉编译 | `docs/Compilation_Environment_Setup_Guide.md`（本机另有 KB `12_compilation_env.md`） |

---

## 二、直接拿 `main.cc` 做 ROS 节点会遇到的问题

| # | 现状 | 影响 | 处理 |
|---|---|---|---|
| 1 | `main()` 一次性：读文件 → 推理 → 退出 | ROS 需要常驻 + 回调 | 替换成 `ros::NodeHandle` + 订阅回调 |
| 2 | 每帧 `malloc/free` 1.2 MB（`yolo11.cc:185`、`:246`） | 增加抖动，约几 ms | 把画布挪进 `app_ctx`，初始化时分配一次 |
| 3 | `post_process` 内部 `printf`（每帧 4~5 条，含 `scale=`/`validCount=`） | 刷屏、拖慢 | 改成 `ROS_DEBUG` 或编译期宏 |
| 4 | `OBJ_CLASS_NUM = 80`（`postprocess.h:12`）、标签路径写死 `./model/coco_80_labels_list.txt`（`postprocess.cc:26`） | **类别名全错**，且数组只读前 4 个也不报错 | 改成 4 + 换 4 行标签文件 |
| 5 | 无并发/丢帧策略 | 处理慢于输入时队列堆积、延迟越来越大 | 订阅队列设 1 |
| 6 | 结果结构体只有 `count` + 数组 | 无法带 `stamp`/`frame_id` | 回调里填 Header |
| 7 | 错误处理是 `printf` + `goto out` | 节点不崩但静默失败 | 换成 `ROS_ERROR` + 状态位 |
| 8 | 图像源是文件 | 板端无摄像头设备（`/dev/video*` 只有编解码节点） | 见 3.2 |

---

## 三、ROS Noetic 集成方案

### 3.1 板端环境现状（实测）

> **2026-11-27 更新**：本节是撰写时的快照。此后板端已装 `usb_cam` 0.3.7、接入 USB 相机（`/dev/video0` 采集，实测约 16.5 fps），并在 `~/ROS/rescue_robot`（分支 `feng/deploy`）建好 catkin 工作空间且编译通过。当前状态以 `doc/archive/rescue/deployment_guide.md` 和 `doc/yolo/HANDOFF_ROS_DEPLOYMENT.md` §2 为准。

| 项目 | 状态 | 说明 |
|---|---|---|
| ROS Noetic | ✅ 已安装（234 个包） | `/opt/ros/noetic`，`catkin_make` 可用 |
| g++ / cmake / make | ✅ 9.4.0 / 3.x | 板上直接编译可行 |
| OpenCV | ✅ 4.2.0（apt） | 与 ROS 一致 |
| `image_transport` | ✅ | 可用 |
| `vision_msgs` | ❌ 未安装 | 用自定义消息替代 |
| `usb_cam` | ❌ 未安装 | 见下 |
| 摄像头设备 | ❌ `/dev/video*` 只有 `video-dec0/enc0`（编解码节点） | 需要 USB 摄像头或远程图像 |
| `cv_bridge` | ⚠️ **导入失败**（`cv_bridge_boost` 初始化异常） | 规避：不经过 cv_bridge |
| librknnrt | ✅ 1.6.0（`/usr/lib/librknnrt.so`） | 已验证可推理 |
| librga | ✅ `libRGA.so.2` + `/usr/include/rga` | letterbox 可用硬件加速 |
| `rknn_api.h` | ❌ 系统里没有 | 从 `rknn-toolkit2/rknpu2/runtime/Linux/librknn_api/include` 取 |
| catkin 工作空间 | ❌ 没有 | 需要新建 `~/catkin_ws` |

**关于 `cv_bridge` 失败**：这不是本项目的代码问题，是板端 ROS 包的一个已知 ARM64 兼容问题（`ldd` 无缺失库，纯导入异常）。规避方式很简单而且更快——直接读 `sensor_msgs::Image` 的 `data` 字段构造 `cv::Mat`，不经过 cv_bridge：

```cpp
cv::Mat img(msg->height, msg->width, CV_8UC3,
            const_cast<uint8_t*>(msg->data.data()), msg->step);
```

### 3.2 图像来源的三种选择

| 方案 | 做法 | 优点 | 缺点 |
|---|---|---|---|
| A. 板端 USB 摄像头 | 装 `ros-noetic-usb-cam`，订阅 `/usb_cam/image_raw` | 自包含 | 需要联网装包；需要摄像头硬件 |
| B. 远程图像 | PC 端（或另一台设备）发布图像，板端订阅 | 零硬件改动，适合先跑通 | 依赖网络与 ROS master 配置 |
| **C. 离线/回放** | `rosbag play` 或单张图片循环发布 | **最适合先把链路跑通** | 不是实时 |

建议：**先用 C 打通链路**（不涉及硬件），再切 A 或 B。

### 3.3 包结构与文件清单

```
~/catkin_ws/src/rescue_yolo11/
├── package.xml
├── CMakeLists.txt
├── msg/
│   └── Detection2D.msg          # 自定义消息（板端无 vision_msgs）
├── config/
│   └── rescue_labels.txt        # 4 行：material/danger/core/casualty
├── include/
│   ├── yolo11.h                 # 复制自示例
│   └── postprocess.h            # 复制自示例（OBJ_CLASS_NUM 改 4）
└── src/
    ├── yolo11.cc                # 复制自 rknpu2/yolo11.cc（可选零拷贝版）
    ├── postprocess.cc           # 复制自示例（标签路径改、printf 去掉）
    └── yolo11_node.cpp          # 新写，替代 main.cc
```

外部源码依赖（不复制，通过 include/链接引用）：

| 依赖 | 路径 | 用途 |
|---|---|---|
| `rknn_api.h` | `rknn-toolkit2/rknpu2/runtime/Linux/librknn_api/include` | NPU 接口 |
| `image_utils.c` / `file_utils.c` | `rknn_model_zoo/utils/` | letterbox（RGA）、文件读取 |
| `stb_image.h` | `rknn_model_zoo/3rdparty/stb_image/` | image_utils 依赖 |
| `librga` | 系统 `/usr/lib/aarch64-linux-gnu/librga.so` | 硬件缩放 |

> 若想彻底避免 utils 依赖，可以用 `cv::resize` + `copyMakeBorder` 自己实现 letterbox（算法见 1.4）。
> 代价是 CPU 时间：3072×4096 源图约 10~20 ms，1280×720 约 2~3 ms。**推荐仍用 image_utils + RGA**。

### 3.4 节点设计

**消息定义**（`msg/Detection2D.msg`）

```
std_msgs/Header header
uint8  class_id
string class_name
float32 score
uint16 x1
uint16 y1
uint16 x2
uint16 y2
```

**话题**

| 方向 | 话题 | 类型 | 参数名 |
|---|---|---|---|
| 订阅 | `/camera/image_raw` | `sensor_msgs/Image` | `~image_topic` |
| 发布 | `/rescue/detections` | `rescue_yolo11/Detection2D[]` | `~det_topic` |
| 发布（调试） | `/rescue/debug_image` | `sensor_msgs/Image` | `~debug_image`（默认 false） |

**参数**

| 参数 | 默认 | 说明 |
|---|---|---|
| `~model_path` | `.../best_rk3588_i8.rknn` | 模型路径 |
| `~labels_path` | `config/rescue_labels.txt` | 类别名 |
| `~conf_threshold` | 0.5 | 依据评估报告建议（0.25 会多出低分误检） |
| `~nms_threshold` | 0.45 | 与 demo 一致 |
| `~queue_size` | 1 | 丢帧策略 |

**节点骨架（关键逻辑，非最终代码）**

```cpp
class Yolo11Node {
  rknn_app_context_t ctx_;          // 复用示例上下文
  ros::Subscriber sub_;
  ros::Publisher det_pub_, img_pub_;

  void onInit() {
    init_post_process();            // 改：读 4 行标签
    init_yolo11_model(model_path, &ctx_);
  }

  void imageCb(const sensor_msgs::ImageConstPtr& msg) {
    // 1) sensor_msgs::Image -> image_buffer_t（零拷贝，不复制像素）
    image_buffer_t src{};
    src.width  = msg->width;  src.height = msg->height;
    src.format = IMAGE_FORMAT_RGB888;         // 仅当 encoding == "rgb8"
    src.virt_addr = const_cast<unsigned char*>(msg->data.data());
    src.size   = msg->data.size();

    // 2) 复用示例推理
    object_detect_result_list results;
    inference_yolo11_model(&ctx_, &src, &results);

    // 3) 转成 ROS 消息发布（坐标已是原图像素）
  }
};
```

> `encoding` 需要处理：`rgb8` 直接可用；`bgr8` 要先交换通道（`cv::cvtColor`，720p 约 1 ms），否则绿/蓝会串——这个项目四类靠颜色区分，串色会直接导致类别错误。

### 3.5 需要修改的代码清单（最小改动）

| 文件 | 改什么 | 工作量 |
|---|---|---|
| `yolo11_node.cpp` | 新写，约 200 行 | 主体工作 |
| `postprocess.h` | `OBJ_CLASS_NUM 80 → 4` | 1 行 |
| `postprocess.cc` | 标签路径改成参数；`printf` 改为 `ROS_DEBUG` 或删除 | 5~10 行 |
| `config/rescue_labels.txt` | 4 行类别名 | 新建 |
| `package.xml` / `CMakeLists.txt` | 照 catkin 模板 | 约 60 行 |
| `msg/Detection2D.msg` | 新建 | 10 行 |
| `yolo11.cc` / `yolo11.h` | **不改** | 0 |
| `postprocess.cc` 算法部分 | **不改** | 0 |

### 3.6 构建方式

板上直接编译（aarch64 原生，无需交叉编译）：

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
# 拷贝包
cd ~/catkin_ws && source /opt/ros/noetic/setup.bash && catkin_make -DCMAKE_BUILD_TYPE=Release
```

`CMakeLists.txt` 里需要注意的三点：

1. `include_directories` 加：`.../librknn_api/include`、`rknn_model_zoo/utils`、`rknn_model_zoo/3rdparty/stb_image`、`/usr/include/rga`
2. 编译 `image_utils.c` 时加 `-DDISABLE_LIBJPEG`（避免依赖 turbojpeg，ROS 图像不需要 JPEG 解码）
3. `target_link_libraries` 加：`rknnrt`、`rga`、`pthread`

### 3.7 性能与线程模型

- 单帧耗时实测：算子 18 ms，端到端（含 I/O）32~39 ms → **约 25~30 FPS 上限**。
- 订阅队列设为 1，回调里同步推理：处理不过来就丢帧，**保证延迟不累积**。
- 不要在回调里做 `cv::imwrite`/`imshow`/大图拷贝；调试图用参数开关。
- 若后续要提帧率，优先级：预分配画布 → 零拷贝输入 → 去掉 printf → 降输入分辨率。

---

## 四、分阶段实施计划

| 阶段 | 内容 | 验收标准 |
|---|---|---|
| **P0 骨架** | 建包、复制核心代码、写节点、用单张图片循环发布 | 节点能启动、能收到图、日志里出现正确类别与坐标 |
| **P1 链路** | 接图像源（回放/摄像头/远程），发布检测结果 | `rostopic echo` 能持续看到结果，延迟稳定 |
| **P2 对齐** | 用 val 里的图逐张对比 PC 端结果 | 类别、数量、坐标与 PC 一致（偏差 < 5 px） |
| **P3 优化** | 预分配、零拷贝、去 printf | 端到端耗时下降，帧率稳定 |
| **P4 集成** | 与下游业务节点联调 | 下游能消费 Detection2D 数组 |

---

## 五、风险与对策

| 风险 | 影响 | 对策 |
|---|---|---|
| `cv_bridge` 在板上不可用 | 无法用常规写法转图 | 直接读 `msg->data` 构造 `image_buffer_t`（已规避） |
| 无摄像头设备 | 无法实时输入 | 先回放/远程图像，需要实时再装 `usb_cam` |
| 类别数写死 80 | 标签全错但**不报错** | 必须改 `OBJ_CLASS_NUM` 与标签文件，P2 阶段用已知图验证 |
| 通道顺序 rgb8/bgr8 | 颜色类判错 | 订阅时检查 `encoding`，bgr8 先转换 |
| 板端 runtime 1.6.0 vs 工具链 2.5.0 | 未验证的组合 | 当前实测正常；量产前对齐版本 |
| 无 `rknn_api.h` | 编译失败 | 从 `rknn-toolkit2/rknpu2/runtime/Linux/librknn_api/include` 引用 |

---

## 六、建议的下一步

1. **先做 P0**：不需要摄像头，用一张图循环发布成 `sensor_msgs/Image` 就能把整条链路验证通。
2. 我可以直接生成包骨架（`package.xml`、`CMakeLists.txt`、`yolo11_node.cpp`、消息定义、标签文件），你审阅后推到板上编译。
3. 需要你确认两点：
   - **图像来源**：USB 摄像头 / 另一台机器发布 / 先用回放？
   - **下游消费方式**：自定义 `Detection2D` 数组是否够用？还是需要标准 `vision_msgs`（需在板上装包）或直接发布带框图像？

---

## 附：关键代码位置索引

| 功能 | 位置 |
|---|---|
| 模型初始化 | `rknpu2/yolo11.cc:34-136` |
| 单帧推理 | `rknpu2/yolo11.cc:158-249` |
| 量化判断 | `rknpu2/yolo11.cc:103` |
| letterbox（填充 114） | `rknpu2/yolo11.cc:167,193` |
| 输出不反量化 | `rknpu2/yolo11.cc:228` |
| 后处理主入口 | `postprocess.cc:506` |
| score_sum 粗筛 | `postprocess.cc:455-460` |
| DFL 解码 | `postprocess.cc:472-480` |
| NMS | `postprocess.cc:109-144` |
| 坐标反变换 | `postprocess.cc:639-650` |
| 类别数与标签路径 | `postprocess.h:12`、`postprocess.cc:26` |
| 零拷贝输入 | `rknpu2/yolo11_zero_copy.cc:85-113` |
