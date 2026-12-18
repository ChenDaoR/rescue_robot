# YOLO11 RKNN → ROS Noetic 部署交接说明

> 项目：rescue1 目标检测（4 类）
> 目标平台：LubanCat 4 / RK3588S，Ubuntu 20.04，ROS Noetic
> 交付方：模型与 NPU 侧 ｜ 接收方：ROS 部署侧
> 版本：v1.0 ｜ 日期：2026-11-26

---

## 0. 交接范围

| 类别 | 内容 | 负责方 |
|---|---|---|
| 模型与推理内核 | `.rknn` 模型、C++ 推理/后处理代码、精度与性能评估 | **交付方（已完成）** |
| ROS 节点 | catkin 包、节点程序、消息定义、编译、联调 | **ROS 部署侧（本文档指导对象）** |
| 图像源 | 摄像头 / 远程图像 / 回放的选定与接入 | ROS 部署侧（需要业务方确认，见 §10） |
| 下游消费 | 检测结果的消息格式与话题名 | ROS 部署侧与下游共同确认 |

**一句话**：NPU 推理这块不用你们重写，样例代码可以直接复用；你们的工作集中在"把图像接进来、把结果发出去"。

---

## 1. 你收到的物料

| 物料 | 路径 | 用途 |
|---|---|---|
| 模型文件 | `best_rk3588_i8.rknn`（4.0 MB） | 板端加载的 int8 模型 |
| 类别标签 | 见 §3.2，需自己建 4 行文本 | 类别名 |
| C++ 推理代码 | `yolo11_example/cpp/`（样例） | **复用对象**：`rknpu2/yolo11.cc`、`postprocess.cc/h`、`yolo11.h` |
| 公共工具 | `rknn_model_zoo/utils/`、`rknn_model_zoo/3rdparty/stb_image/` | letterbox（RGA）、文件读取 |
| NPU 头文件 | `rknn-toolkit2/rknpu2/runtime/Linux/librknn_api/include/` | `rknn_api.h` |
| 模型评估报告 | `project/rescue1/evaluation/REPORT.md` | 精度/性能基线，验收时对照 |
| C++ 代码分析报告 | `project/rescue1/ros_integration/REPORT_CPP_ANALYSIS_AND_ROS_PLAN.md` | 想深入理解代码时看这份 |

> 板上已有 `librknnrt.so`（1.6.0）与 `librga.so`，不需要再装。

**模型已验证的事实**（可直接引用）：

- 4 类：`0 material / 1 danger / 2 core / 3 casualty`，**顺序不可更改**
- 输入 640×640，输出 9 个张量
- 在板上实测：算子 18.0 ms/帧，端到端 32~39 ms（约 26~31 FPS）
- 与 fp32 相比 mAP50 仅下降 0.34 个点

---

## 2. 板端环境现状（已实测，直接按此排期）

| 项目 | 状态 | 说明 |
|---|---|---|
| ROS Noetic | ✅ 已装（234 个包） | `/opt/ros/noetic`，`catkin_make` 可用 |
| g++ / cmake | ✅ 9.4.0 / 3.x | 板上原生编译，**不需要交叉编译** |
| OpenCV | ✅ 4.2.0 | 与 ROS 一致 |
| `image_transport` | ✅ | 可用于发布调试图像 |
| `vision_msgs` | ❌ 未装 | **用自定义消息**（本文档已给出） |
| `usb_cam` | ✅ 已装 **0.3.7**（2026-11-27） | `rescue_control` 相机节点按 0.3.7 接口适配（`start()` 需 `color_format`） |
| 摄像头设备 | ✅ 已接 USB 相机（Realtek `0bda:5844`） | `/dev/video0` 采集、`/dev/video1` metadata；实测约 **16.5 fps**（MJPG/YUYV 相同） |
| `cv_bridge` | ⚠️ **导入报错**（`cv_bridge_boost` 初始化异常） | **不要用 cv_bridge**，按 §5.3 直接读 `msg->data` |
| `librknnrt.so` | ✅ 1.6.0 | 模型已验证可加载 |
| `librga.so.2` + `/usr/include/rga` | ✅ | letterbox 硬件加速 |
| `rknn_api.h` | ❌ 系统无 | 从仓库路径引用 |
| catkin 工作空间 | ✅ `~/ROS/rescue_robot`（分支 `feng/deploy`） | `catkin build` 已通过；相机/部署细节见 `doc/archive/rescue/deployment_guide.md` |

> 上表 camera / usb_cam / 工作空间三行已按 2026-11-27 实测更新；其余行仍是交接时状态。

---

## 3. 关键前提（务必先读）

### 3.1 必须改的常量

样例代码默认是 COCO 80 类，**不改会静默出错**（不报错，但类别名全错）：

| 文件 | 行 | 原值 | 改为 |
|---|---|---|---|
| `postprocess.h` | 12 | `#define OBJ_CLASS_NUM 80` | `4` |
| `postprocess.cc` | 26 | `#define LABEL_NALE_TXT_PATH "./model/coco_80_labels_list.txt"` | 改为你的标签路径（建议做成参数，见 §5.4） |

### 3.2 标签文件（4 行，顺序固定）

新建 `rescue_labels.txt`：

```
material
danger
core
casualty
```

> 训练侧历史上有个 `causalty` 的拼写错误文件，**不要用**，以 `casualty` 为准。

### 3.3 预处理约定（不要改）

| 环节 | 约定 |
|---|---|
| 缩放 | letterbox，保持长宽比，不拉伸 |
| 填充色 | **114 灰**（`yolo11.cc:167` 的 `bg_color`），与训练一致，**不要改成 0** |
| 通道序 | RGB。模型输入是 `rgb8`；上游若给 `bgr8` 必须先转换 |
| 归一化 | 无。直接传 uint8，mean/std 已烘焙进模型 |
| 输入尺寸 | 640×640（代码从模型属性读取，不用写死） |

---

## 4. 目标架构

```
┌──────────────┐   sensor_msgs/Image    ┌─────────────────────────────┐
│ 图像源        │ ─────────────────────▶ │ rescue_yolo11 节点           │
│ (相机/回放)   │      rgb8/bgr8         │  ├ letterbox (RGA, pad 114)  │
└──────────────┘                        │  ├ rknn_run (NPU)            │
                                        │  ├ 后处理 (DFL/NMS)          │
                                        │  └ 反算到原图坐标             │
                                        └───────────┬─────────────────┘
                                                    │ Detection2D[]
                                                    ▼
                                        ┌─────────────────────────────┐
                                        │ 下游业务节点                  │
                                        └─────────────────────────────┘
```

---

## 5. 实施步骤

### 5.1 建包

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws/src/rescue_yolo11/{src,include,msg,config,launch}
cd ~/catkin_ws/src/rescue_yolo11
```

**`package.xml`**

```xml
<?xml version="1.0"?>
<package format="2">
  <name>rescue_yolo11</name>
  <version>0.1.0</version>
  <description>RKNN YOLO11 detector node for RK3588</description>
  <maintainer email="you@example.com">ros deploy</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>catkin</buildtool_depend>
  <build_depend>message_generation</build_depend>
  <build_depend>roscpp</build_depend>
  <build_depend>sensor_msgs</build_depend>
  <build_depend>std_msgs</build_depend>
  <build_depend>image_transport</build_depend>

  <exec_depend>message_runtime</exec_depend>
  <exec_depend>roscpp</exec_depend>
  <exec_depend>sensor_msgs</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>image_transport</exec_depend>
</package>
```

**`msg/Detection2D.msg`**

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

> 板上没装 `vision_msgs`，所以用自定义消息。如果下游坚持要标准消息，再另装包——但那需要联网。

### 5.2 复制核心代码

```bash
ZOO=/home/feng/misc/rknn_tool/rknn_model_zoo
CPP=$ZOO/project/rescue1/yolo11_example/cpp

cp $CPP/yolo11.h            include/
cp $CPP/postprocess.h       include/
cp $CPP/postprocess.cc      src/
cp $CPP/rknpu2/yolo11.cc    src/
```

然后按 §3.1 改两个常量。

> 也可以直接用 `rknpu2/yolo11_zero_copy.cc`（零拷贝版），性能更好。建议**先用普通版跑通，再换零拷贝**，出问题好定位。

### 5.3 写节点 `src/yolo11_node.cpp`

核心就是"把 `main.cc` 换成订阅回调"。以下为可直接改用的骨架：

```cpp
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <image_transport/image_transport.h>

#include <opencv2/opencv.hpp>

#include "yolo11.h"
#include "rescue_yolo11/Detection2D.h"

class Yolo11RosNode {
public:
    bool init() {
        ros::NodeHandle pnh("~");
        pnh.param<std::string>("model_path",  model_path_, "");
        pnh.param<std::string>("image_topic", image_topic_, "/camera/image_raw");
        pnh.param<std::string>("det_topic",   det_topic_, "/rescue/detections");
        pnh.param("publish_debug_image", debug_img_, false);

        if (init_post_process() != 0) {           // 加载 4 行标签
            ROS_ERROR("init_post_process failed");
            return false;
        }
        if (init_yolo11_model(model_path_.c_str(), &ctx_) != 0) {
            ROS_ERROR("init_yolo11_model failed: %s", model_path_.c_str());
            return false;
        }

        det_pub_ = nh_.advertise<rescue_yolo11::Detection2D>(det_topic_, 10);
        if (debug_img_) it_ = new image_transport::ImageTransport(nh_);
        if (debug_img_) img_pub_ = it_->advertise("~debug_image", 1);

        sub_ = nh_.subscribe(image_topic_, 1, &Yolo11RosNode::imageCb, this);
        ROS_INFO("yolo11 node ready, subscribe %s", image_topic_.c_str());
        return true;
    }

    void imageCb(const sensor_msgs::ImageConstPtr& msg) {
        image_buffer_t src{};
        cv::Mat converted;                        // 仅在需要换通道时使用

        if (msg->encoding == "rgb8") {
            src.format    = IMAGE_FORMAT_RGB888;
            src.virt_addr = const_cast<unsigned char*>(msg->data.data());
        } else if (msg->encoding == "bgr8") {
            cv::Mat bgr(msg->height, msg->width, CV_8UC3,
                        const_cast<uint8_t*>(msg->data.data()), msg->step);
            cv::cvtColor(bgr, converted, cv::COLOR_BGR2RGB);
            src.format    = IMAGE_FORMAT_RGB888;
            src.virt_addr = converted.data;
        } else {
            ROS_WARN_THROTTLE(5.0, "unsupported encoding: %s", msg->encoding.c_str());
            return;
        }

        src.width  = msg->width;
        src.height = msg->height;
        src.size   = msg->width * msg->height * 3;

        object_detect_result_list results;
        if (inference_yolo11_model(&ctx_, &src, &results) != 0) {
            ROS_ERROR_THROTTLE(1.0, "inference failed");
            return;
        }

        rescue_yolo11::Detection2D det;
        det.header = msg->header;                  // 关键：透传时间戳
        for (int i = 0; i < results.count; ++i) {
            auto& r = results.results[i];
            det.class_id   = r.cls_id;
            det.class_name = coco_cls_to_name(r.cls_id);
            det.score      = r.prop;
            det.x1 = r.box.left;  det.y1 = r.box.top;
            det.x2 = r.box.right; det.y2 = r.box.bottom;
            det_pub_.publish(det);
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher  det_pub_;
    image_transport::ImageTransport* it_ = nullptr;
    image_transport::Publisher img_pub_;

    rknn_app_context_t ctx_{};
    std::string model_path_, image_topic_, det_topic_;
    bool debug_img_ = false;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "rescue_yolo11");
    Yolo11RosNode node;
    if (!node.init()) return 1;
    ros::spin();
    return 0;
}
```

**要点说明**

1. **不要用 `cv_bridge`**（板上导入会崩）。直接读 `msg->data` 构造 `image_buffer_t`，零拷贝。
2. **队列长度用 1**：处理不过来就丢帧，避免延迟累积。
3. **`header` 原样透传**，下游做时间对齐要用。
4. 发布的是**逐条消息**，如果要一次发整帧结果，可以把消息改成数组（`Detection2D[]`），看下游习惯。
5. `results.count` 最大 128（`OBJ_NUMB_MAX_SIZE`），不会溢出。
6. 坐标已经是**原图像素坐标**，不需要再换算。

### 5.4 让阈值可调（可选，但建议）

样例中阈值写死在 `yolo11.cc:165-166`：

```cpp
const float nms_threshold = NMS_THRESH;      // 0.45
const float box_conf_threshold = BOX_THRESH; // 0.25
```

两种做法：

- **省事**：直接改 `postprocess.h` 里的宏（`BOX_THRESH` 建议先设 **0.5**，依据见评估报告：0.25 会多出低分误检）。
- **推荐**：给 `inference_yolo11_model()` 增加两个参数，由节点参数传入。改动约 3 行，不影响算法。

### 5.5 降低日志噪音（必须做）

`postprocess.cc` 的 `process_i8()` 末尾每帧打印 4 条（`validCount=`、`grid h-w`），`post_process` 里还有 `scale=` 等。**实时运行时必须去掉或改成 `ROS_DEBUG`**，否则串口刷屏且拖慢。

同样，`yolo11.cc:215` 的 `printf("rknn_run\n")` 也要去掉。

### 5.6 `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(rescue_yolo11)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2")

find_package(catkin REQUIRED COMPONENTS
  roscpp sensor_msgs std_msgs image_transport message_generation)

add_message_files(FILES Detection2D.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS roscpp sensor_msgs std_msgs message_runtime)

# ==== 按实际路径修改 ====
set(ZOO   /home/feng/misc/rknn_tool/rknn_model_zoo)
set(RKNN  /home/feng/misc/rknn_tool/rknn-toolkit2/rknpu2/runtime/Linux/librknn_api)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${RKNN}/include
  ${ZOO}/utils
  ${ZOO}/3rdparty/stb_image
  /usr/include/rga
)

add_executable(yolo11_node
  src/yolo11_node.cpp
  src/yolo11.cc
  src/postprocess.cc
  ${ZOO}/utils/image_utils.c
  ${ZOO}/utils/file_utils.c
)

target_compile_definitions(yolo11_node PRIVATE DISABLE_LIBJPEG)

target_link_libraries(yolo11_node
  ${catkin_LIBRARIES}
  rknnrt
  rga
  pthread
)

add_dependencies(yolo11_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

install(TARGETS yolo11_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
```

编译要点：

- `-DDISABLE_LIBJPEG` 避免依赖 turbojpeg（ROS 图像不需要解 JPEG）。
- `/usr/include/rga` 必须加，板上的 `im2d.h` 在那个目录。
- 不需要定义 `LIBRGA_IM2D_HANDLE`（那只是 RGA 的另一种调用方式，非必需）。
- 不需要 `image_drawing.c`（除非你要画框存图）。

### 5.7 编译

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### 5.8 启动

**`launch/yolo11.launch`**

```xml
<launch>
  <node pkg="rescue_yolo11" type="yolo11_node" name="rescue_yolo11" output="screen">
    <param name="model_path"  value="/opt/models/best_rk3588_i8.rknn"/>
    <param name="image_topic" value="/camera/image_raw"/>
    <param name="det_topic"   value="/rescue/detections"/>
    <param name="publish_debug_image" value="false"/>
  </node>
</launch>
```

```bash
roslaunch rescue_yolo11 yolo11.launch
```

---

## 6. 没有摄像头时怎么先验证

**强烈建议先做这一步**，不依赖任何硬件。

### 6.1 用一张图循环发布（不用 cv_bridge）

保存为 `~/test_pub.py`，在板上运行：

```python
#!/usr/bin/env python3
import rospy, cv2
from sensor_msgs.msg import Image

rospy.init_node('fake_camera')
pub = rospy.Publisher('/camera/image_raw', Image, queue_size=1)
img = cv2.imread('/home/feng/test.jpg')      # 换成任意一张图
rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

msg = Image()
msg.header.frame_id = 'camera'
msg.height, msg.width = rgb.shape[:2]
msg.encoding = 'rgb8'
msg.step = rgb.shape[1] * 3

rate = rospy.Rate(5)
while not rospy.is_shutdown():
    msg.header.stamp = rospy.Time.now()
    msg.data = rgb.tobytes()
    pub.publish(msg)
    rate.sleep()
```

### 6.2 检查结果

```bash
rostopic hz /camera/image_raw          # 输入是否在跑
rostopic echo /rescue/detections       # 是否有检测结果
rostopic bw /rescue/detections
```

### 6.3 与 PC 端结果对齐

用 `project/rescue1/src/val/images/` 里的图发布，结果应与评估报告一致：
- `IMG_20261105_192700.jpg` 应得到 4 个框（danger×2 / casualty / core）
- 类别、数量必须一致，坐标误差应在几像素内

---

## 7. 验收标准

| 类别 | 标准 |
|---|---|
| 功能 | 节点启动无报错；订阅图像后持续输出检测；`header` 时间戳正确透传 |
| 正确性 | 用 §6.3 的图验证类别与数量正确；类别名与 `material/danger/core/casualty` 一致 |
| 性能 | 单帧端到端 ≤ 45 ms；5 FPS 输入下不出现延迟累积（队列 1 时表现为丢帧而非积压） |
| 稳定性 | 连续运行 30 分钟无崩溃、无内存增长（`top` 观察 RSS 稳定） |
| 异常 | 收到非 rgb8/bgr8 图像时告警并跳过，不崩溃 |

---

## 8. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 类别名全是 person/car 之类 | 没改 `OBJ_CLASS_NUM` 或标签文件 | 按 §3.1 改，重新编译 |
| 颜色类全都判错 | 上游给的是 `bgr8`，没转 RGB | 按 §5.3 转换 |
| 框位置整体偏移 | letterbox 填充色被改成 0 | 恢复 114 |
| 编译找不到 `im2d.h` | 没加 `/usr/include/rga` | 加 include 路径 |
| 编译找不到 `rknn_api.h` | 没加 RKNN include 路径 | 按 §5.6 加 |
| `import cv_bridge` 报错 | 板端已知问题 | 不要用 cv_bridge |
| 运行时提示节点无输出但也不报错 | 图像 encoding 不匹配被跳过 | 看 `ROS_WARN` 日志 |
| 跑一会儿越来越慢 | 订阅队列太大、帧堆积 | 队列设 1 |
| 板端报 `RKNN model version not match` | 曾出现于旧工具链 | 当前组合验证通过；若出现请联系交付方 |

---

## 9. 红线（不要改）

1. **不要改预处理约定**：640 输入、pad 114、RGB、不做归一化。
2. **不要改后处理算法**：DFL 解码、NMS、坐标反变换都已经验证过；改了要重新做精度回归。
3. **不要改类别顺序**：`0 material / 1 danger / 2 core / 3 casualty`。
4. **不要用 `cv_bridge`**。
5. **不要用 `format='rknn'` 之外的 ONNX 重新转换**（模型已经给好，直接用）。
6. 如果确实需要改上述任一项，请先联系交付方，并提供改动前后的对比结果。

---

## 10. 需要你回复确认的事项

| # | 问题 | 影响 |
|---|---|---|
| 1 | ~~图像来源最终选哪种？~~ **已确定（2026-11-27）：板端 USB 摄像头** | 已装 `usb_cam` 0.3.7；`rescue_control` 发布 `/camera1/image_raw`，节点直接订阅即可 |
| 2 | ~~检测结果是一次发一条还是一帧数组？~~ **已按一帧数组实现（2026-11-27）** | `rescue_control/Detection2DArray`：每帧一条，header 与输入图像一致，无目标时为空数组 |
| 3 | ~~下游是否需要带框图？~~ **已实现（2026-11-28）** | `~cameraN/publish_debug_image:=true`（逐路）时发布 `<cameraN>/debug_image`（`rgb8`，画框 + `类别 置信度` 标注，颜色按类别固定，线宽/字号随分辨率缩放） |
| 4 | 下游对 `conf` 阈值的期望？ | 部署默认取 **0.8**，参数 `~conf_threshold` 可调 |
| 5 | 节点运行频率目标（5/15/30 FPS）？ | 已确认相机实际只有 ~16.5 fps；当前每帧都推理，无零拷贝 |

---

## 11. 附录

### 11.1 关键代码位置

| 功能 | 位置 |
|---|---|
| 模型初始化 | `yolo11.cc:34-136` |
| 单帧推理 | `yolo11.cc:158-249` |
| letterbox（填充色） | `yolo11.cc:167,193` |
| 阈值（硬编码） | `yolo11.cc:165-166` |
| 后处理入口 | `postprocess.cc:506` |
| 类别数与标签路径 | `postprocess.h:12`、`postprocess.cc:26` |
| 结果结构体 | `postprocess.h:18-28` |

### 11.2 调试命令

```bash
rostopic list
rostopic hz /rescue/detections
rostopic echo -n1 /rescue/detections
rqt_image_view /camera/image_raw          # 需要 GUI 转发
top -p $(pgrep -f yolo11_node)            # 看 CPU/RSS
```

### 11.3 参考资料

- `project/rescue1/evaluation/REPORT.md` — 模型精度/性能实测数据
- `project/rescue1/ros_integration/REPORT_CPP_ANALYSIS_AND_ROS_PLAN.md` — C++ 代码逐段解析
- `rknn_model_zoo/docs/Compilation_Environment_Setup_Guide.md` — 若需要交叉编译
- 《RKNN Runtime C API》— `rknn_init` / `rknn_run` / 零拷贝接口

### 11.4 板上已有的相关文件

| 文件 | 位置 |
|---|---|
| 模型 | 由交付方提供，建议放 `/opt/models/` |
| `librknnrt.so` | `/usr/lib/librknnrt.so` |
| `librga.so.2` | `/usr/lib/aarch64-linux-gnu/` |
| RGA 头文件 | `/usr/include/rga/` |
| ROS | `/opt/ros/noetic/` |
