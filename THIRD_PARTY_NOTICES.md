# 第三方代码和场景资源

本仓库保留了参赛工程使用的依赖、模型和场景，便于查阅实现并复现仿真。各部分的作者、版权与许可按相应源文件和上游说明保留。

| 组件 | 说明 |
| --- | --- |
| [Ultralytics](src/ultralytics) | 随附源码声明版本 8.4.37，保留上游标注并附上 [AGPL-3.0 许可文本](src/ultralytics/LICENSE)，来自 [Ultralytics v8.4.37](https://github.com/ultralytics/ultralytics/blob/v8.4.37/LICENSE)。 |
| [YOLO ROS 节点](src/yolo_ros) | 见包内的 [GPL-3.0 许可文本](src/yolo_ros/LICENSE)。随附的 best.pt 用于仿真场景中的人物立牌检测。 |
| [路径跟踪控制器](src/regulated_pure_pursuit_controller) | 见 [Apache-2.0 许可文本](src/regulated_pure_pursuit_controller/LICENSE)。 |
| [航点编辑工具](src/waypoint_editor_ros1) | 见 [Apache-2.0 许可文本](src/waypoint_editor_ros1/LICENSE)。 |
| 机器人和场景 | 机器人网格、导出工具和 Gazebo 模型保留各自来源说明。人物立牌、地图、车辆背景使用比赛物料。 |
| 模拟车牌 | 各模型的贴图来源记录见[第一块](src/robot_simulation/models/plate_yue_a1314u/SOURCE.md)、[第二块](src/robot_simulation/models/plate_yue_b5f7q2/SOURCE.md)及[第三块](src/robot_simulation/models/plate_yue_a3m8k6/SOURCE.md)。 |
| 建模工具 | [立牌建模工具](src/robot_simulation/skills/gazebo-image-placard)用于素材制作，运行巡检时使用已经导出的资源。 |

仓库未对所有第三方代码、模型与比赛素材统一授予再分发许可。复用前请分别核对相应来源和使用条件。
