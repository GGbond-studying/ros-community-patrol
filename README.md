# 智慧社区自主巡检机器人

基于 ROS Noetic 和 Gazebo 11 的社区巡检仿真。机器人沿 A、B 两条街道行驶，在路口识别信号灯，按街道统计人物立牌，并读取三块模拟车牌。

[运行指南](docs/run.md) · [航点表](src/robot_navigation/config/com.csv) · [任务调度](src/robot_navigation/scripts/mission.py) · [全部识别截图](docs/images/recognition-contact-sheet.jpg)

## 完整巡检

2026 年 10 月 13 日，机器人在 Gazebo 中跑完全程，仿真用时 **89.186 秒**。经过 14 个航点时，机器人与目标点的距离均小于 0.1 米。

| 行驶轨迹 | 红灯停车位置 |
| :---: | :---: |
| ![青线为实际轨迹，黄色数字为航点序号](docs/images/route-audit.png) | ![航点 1 的车身投影与停止线](docs/images/red-stop-detail.png) |

航点 1 遇到红灯，机器人停车等待约 7.6 秒，绿灯亮起后继续行驶。根据红灯期间的 83 个位姿样本，车身投影离停止线最近约 20.55 厘米。到达航点 8 时正好是[绿灯](docs/images/traffic_light_2.jpg)。

| 人物检测 | 车牌识别 | 信号灯检测 |
| :---: | :---: | :---: |
| ![社区与非社区人员立牌](docs/images/person_3.jpg) | ![模拟车牌识别结果](docs/images/plate_2.jpg) | ![红灯检测结果](docs/images/traffic_light_1.jpg) |

- **人物**　A 街 9 人，B 街 7 人，合计 14 名社区人员、2 名非社区人员。机器人在 4 个观察点拍了 5 张照片，其中航点 6 朝两侧各拍一张。每张照片用跨类别 NMS 去重后再累加人数，不跨航点追踪身份。
- **车牌**　航点 10、11、12 依次读出粤A1314U、粤B5F7Q2、粤A3M8K6，均与场景贴图一致。

## 工程结构

任务节点根据当前位置和航点表调用视觉服务。人物、车牌和信号灯识别共用同一路相机图像。

| 模块 | 实现 |
| --- | --- |
| 仿真 | [Gazebo 场景](src/robot_simulation/world/competition.world)与[运动学驱动](src/robot_kinematic_simulator) |
| 导航 | [SmoothWaypointPlanner](src/smooth_waypoint_planner) 生成参考路径，[RPP](src/regulated_pure_pursuit_controller) 跟踪路径 |
| 视觉 | [YOLO 人物检测](src/yolo_ros/src/detect_ros.py)及[模型权重](src/yolo_ros/weights/best.pt)、[百度 OCR](src/robot_navigation/scripts/detect_plate.py)、[信号灯识别](src/robot_navigation/scripts/traffic_light_detector.py) |
| 信号灯 | [控制插件](src/robot_simulation/src/traffic_light_controller.cpp)按红 10 秒、绿 15 秒、黄 3 秒循环。仿真中红灯停车，绿灯和黄灯通行 |
| 轨迹 | [记录器](src/robot_navigation/scripts/trajectory_recorder.py)导出参考路径、实际轨迹和速度指令 |

## 运行

在 Ubuntu 20.04 下按[运行指南](docs/run.md)编译并配置百度 OCR 凭据。依次启动 Gazebo、视觉服务、导航与 RViz，最后运行 `rosrun robot_navigation mission.py`。

巡检加载静态地图，定位使用 Gazebo 真值里程计。需要重新建图时，单独启动 GMapping，键盘控制机器人采集激光数据。

[第三方说明](THIRD_PARTY_NOTICES.md)
