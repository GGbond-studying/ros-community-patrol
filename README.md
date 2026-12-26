# 智慧社区自主巡检机器人

**ROS Noetic · Gazebo 11 · C++ / Python · YOLO · OCR**

机器人沿 14 个航点巡检两条街道。到路口时，它读取信号灯并决定是否停车。到观察点时，它转向指定方向，统计人物立牌并读取模拟车牌。任务结束后，系统输出分街统计、带标注的图像和行驶轨迹。

[运行与验证指南](docs/run.md)　·　[任务调度源码](src/robot_navigation/scripts/mission.py)　·　[查看 10 张任务截图](docs/images/recognition-contact-sheet.jpg)

| 人物分类 | 模拟车牌识别 | 路口信号灯 |
| :---: | :---: | :---: |
| ![人物立牌和类别框](docs/images/person_3.jpg) | ![百度 OCR 读取模拟车牌](docs/images/plate_2.jpg) | ![检测到红灯](docs/images/traffic_light_1.jpg) |

## 一次完整巡检

下面的图片和数据来自 2026 年 10 月 13 日同一轮 Gazebo 仿真。全程用时 **89.186 秒**（仿真时间），14 个航点均进入 0.1 米的任务触发范围。

| 全程轨迹 | 第一个路口的停车位置 |
| :---: | :---: |
| [![实际轨迹与 14 个航点](docs/images/route-audit.png)](docs/images/route-audit.png) | [![停车时车身投影与停止线](docs/images/red-stop-detail.png)](docs/images/red-stop-detail.png) |
| 青线为实际轨迹，黄色数字为航点序号 | 红灯期间采样 83 次，车身投影离停止线最近约 20.55 厘米 |

- **路口**　航点 1 遇到红灯，等待约 7.6 秒后绿灯放行。航点 8 完成人物观察后转向灯面，看到[绿灯](docs/images/traffic_light_2.jpg)后继续行驶。
- **人物**　在 4 个任务点获取 5 张图。其中航点 6 分别朝两侧拍摄。A 街累计 9 人，B 街累计 7 人，合计 14 个社区人员立牌和 2 个非社区人员立牌。
- **车牌**　航点 10、11、12 按顺序识别出三块模拟车牌，结果与场景贴图一致。

这些数据记录一次运行。人次按任务帧累加，跨类别 NMS 用于减少同一帧的重复框，系统没有做跨航点身份追踪。停车余量根据离散位姿样本计算。

## 导航与视觉怎样配合

[任务节点](src/robot_navigation/scripts/mission.py)根据当前位置和[航点表](src/robot_navigation/config/com.csv)判断何时触发观察。三个视觉服务订阅同一路相机图像，任务节点在相应位置调用服务，收到结果后决定下一步动作。

| 环节 | 实现与代码入口 |
| --- | --- |
| 场景与运动 | [Gazebo 场景](src/robot_simulation/world/competition.world)加载道路、信号灯和立牌，[运动学插件](src/robot_kinematic_simulator)执行速度指令。 |
| 导航 | [SmoothWaypointPlanner](src/smooth_waypoint_planner)生成参考路径，[RPP](src/regulated_pure_pursuit_controller)负责跟踪。 |
| 人物统计 | [YOLO 节点](src/yolo_ros/src/detect_ros.py)区分两类立牌，用随仓库提供的 [best.pt](src/yolo_ros/weights/best.pt) 推理。 |
| 信号灯 | [场景插件](src/robot_simulation/src/traffic_light_controller.cpp)控制灯色周期，[视觉节点](src/robot_navigation/scripts/traffic_light_detector.py)从图像判断灯态。仿真规则为红停、绿黄可通行。 |
| 车牌 | [OCR 节点](src/robot_navigation/scripts/detect_plate.py)调用百度 OCR，需要网络和使用者自己的凭据。 |
| 回放分析 | [轨迹记录器](src/robot_navigation/scripts/trajectory_recorder.py)导出参考路径、实际位姿、速度指令和对照图。 |

## 运行条件

建议在 Ubuntu 20.04、ROS Noetic 和 Gazebo 11 环境中运行。请先按[运行指南](docs/run.md)安装依赖、编译并配置 OCR，然后依次启动仿真、视觉服务、导航与 RViz，最后运行任务节点。

巡检使用已有地图和 Gazebo 真值里程计。GMapping 建图单独运行，由键盘控制机器人采集扫描数据。上述结果只覆盖仿真，尚未在实体底盘或端侧 AI 开发板上验证。

## 来源与许可

这是团队比赛工程的展示版本。比赛场景素材、第三方代码和模型各有来源，详见[第三方说明](THIRD_PARTY_NOTICES.md)。
