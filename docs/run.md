# 运行与验证指南

[返回项目首页](../README.md)

## 运行环境

使用Ubuntu 20.04、ROS Noetic和Gazebo 11。已测试环境中的视觉库为PyTorch 2.4.1、Ultralytics 8.3.213，另需torchvision、OpenCV、NumPy、PyYAML、rospkg、requests、Pillow和matplotlib。新环境应核对Python视觉库与系统cv_bridge的兼容性。

| 功能 | 实现 |
|---|---|
| 建图 | GMapping，激光与里程计输入 |
| 仿真定位 | Gazebo真值里程计与固定map→odom |
| 全局路线 | SmoothWaypointPlanner |
| 路径跟踪 | RegulatedPurePursuitController（RPP） |
| 人物检测 | YOLO，community与non-community两类 |
| 车牌识别 | 百度OCR |
| 信号灯控制 | Gazebo C++插件，红10秒、绿15秒、黄3秒 |

## 工程目录

| 目录 | 内容 |
|---|---|
| src/robot_description | 车体、网格和传感器配置 |
| src/robot_simulation | 场景、模型纹理及红绿灯控制插件 |
| src/robot_kinematic_simulator | Gazebo运动学驱动插件 |
| src/robot_navigation | 地图、参数、启动文件、任务与视觉服务 |
| src/smooth_waypoint_planner | 全局参考路线插件 |
| src/regulated_pure_pursuit_controller | RPP跟踪控制器 |
| src/waypoint_editor_ros1 | RViz航点工具与导航服务 |
| src/yolo_ros | 人物检测节点、消息与best.pt |
| src/ultralytics | 检测库源码及许可 |
| config/baidu_ocr.env.example | OCR环境变量示例 |

## 安装依赖与编译

在 Ubuntu 20.04 上准备 ROS Noetic 后，按下面的方式克隆仓库并安装依赖。所有命令从同一个工作空间执行。

```bash
git clone https://github.com/GGbond-studying/ros-community-patrol.git "$HOME/ros-community-patrol"
cd "$HOME/ros-community-patrol"
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
sudo apt-get install ros-noetic-gmapping ros-noetic-map-server ros-noetic-move-base \
  ros-noetic-gazebo-ros-pkgs ros-noetic-rviz ros-noetic-xacro \
  ros-noetic-robot-state-publisher ros-noetic-cv-bridge \
  python3-requests python3-pil python3-matplotlib
catkin_init_workspace src
catkin_make -j2 -l2
source devel/setup.bash
```

请确保 ROS 节点使用的 Python 解释器可以同时导入 cv_bridge、torch 和 ultralytics。历史验证环境导入的 Ultralytics 版本为 8.3.213，工程随附的训练源码版本为 8.4.37。两者应分开看待。训练数据集未随工程分发，巡检使用现有 best.pt，无需重新训练。

## 配置OCR

在工作空间根目录执行以下命令。

```bash
mkdir -p "$HOME/.config/smart-community-competition"
cp config/baidu_ocr.env.example "$HOME/.config/smart-community-competition/baidu_ocr.env"
chmod 600 "$HOME/.config/smart-community-competition/baidu_ocr.env"
nano "$HOME/.config/smart-community-competition/baidu_ocr.env"
```

车牌识别会把相机画面发给百度 OCR 服务。请在本机配置自己的 API Key 和 Secret Key，使用仿真图片验证，不要把凭据放进仓库或录屏。没有配置凭据时无法完成全部车牌任务。

## 启动巡检

打开四个Ubuntu终端，各自先进入工作空间并加载环境。

```bash
cd "$HOME/ros-community-patrol"
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

桌面终端通常无需手动配置DISPLAY。通过SSH启动图形界面时，使用当前桌面会话的DISPLAY与XAUTHORITY。

窗口1启动仿真。

```bash
roslaunch robot_simulation simulation_robot.launch
```

确认机器人入场、仿真时间推进，相机和激光连续输出。模型生成服务可能排队，先检查实际是否入场，避免重复生成。

窗口2启动视觉服务。

```bash
source "$HOME/.config/smart-community-competition/baidu_ocr.env"
mkdir -p "$HOME/competition-results/video-demo-01/pic"
roslaunch robot_navigation vision_tasks.launch save_dir:="$HOME/competition-results/video-demo-01/pic"
```

等待/recognize_person、/recognize_plate和/recognize_traffic_light就绪。该入口已包含YOLO节点，无需再开一份yolo.launch。

窗口3启动导航和RViz。

```bash
roslaunch robot_navigation navigation.launch simulation:=true planner:=rpp localization:=gazebo \
  open_rviz:=true trajectory_output_dir:="$HOME/competition-results/video-demo-01/trajectory"
```

检查RViz载入14个航点，导航状态为IDLE。窗口4运行任务。

```bash
rosrun robot_navigation mission.py
```

由mission启动整条路线，不提前点击Start Nav，也不同时运行第二份mission。正常结束时，终端打印“全部导航和视觉任务完成”和人物总数、分街统计。

## 查看结果

可以用以下命令打开这次运行保存的图片。

```bash
nautilus "$HOME/competition-results/video-demo-01/pic"
```

person_1.jpg至person_5.jpg对应五次人物观察。plate_1.jpg、plate_2.jpg、plate_3.jpg依次对应粤A1314U、粤B5F7Q2、粤A3M8K6。traffic_light_1.jpg与traffic_light_2.jpg保存任务点灯态。未指定save_dir时，默认目录为$HOME/.ros/smart-community-competition/pic。

导航正常退出后，可在以下目录查看轨迹图和 CSV。

```bash
nautilus "$HOME/competition-results/video-demo-01/trajectory/rpp"
```

再次运行时换用video-demo-02等目录，分别保存每轮结果。

## 建图与保存

建图和巡检分开运行。先退出原有任务、导航、视觉及仿真，再从出生位置重新启动仿真。建图期间不运行navigation、map_server或mission，以免重复发布/map和TF。

窗口1启动simulation_robot.launch。窗口2启动GMapping。

```bash
roslaunch robot_navigation mapping.launch open_rviz:=true
```

窗口3运行键盘控制。

```bash
python3 src/robot_navigation/scripts/control_with_camrea.py \
  _enable_preview:=false _linear_speed:=0.15 _angular_speed:=0.6 \
  _save_root:="$HOME/competition-results/video-demo-01/mapping-camera"
```

文件名保留camrea原拼写。w/s/a/d控制移动，空格停车，切换窗口前先停车。低速扫描内外通道，在RViz检查墙体、障碍物和可通行空间。此过程通过键盘驾驶，不包含自主探索模块。

扫描结束后按空格停车，保持窗口2运行。在窗口4保存地图。

```bash
mkdir -p "$HOME/competition-maps/video-demo-01"
roslaunch robot_navigation map_saver.launch map_output:="$HOME/competition-maps/video-demo-01/map"
nautilus "$HOME/competition-maps/video-demo-01"
```

保存结果为map.pgm和map.yaml。新地图放在独立目录，核对覆盖范围、坐标系和14个航点后再用于巡检，不直接覆盖工程内已验证地图。

## 测试与运行范围

在编译并加载环境后的Ubuntu工作空间执行。

```bash
python3 -m unittest discover -s src/robot_navigation/tests -p 'test_*.py'
python3 -m unittest discover -s src/yolo_ros/tests -p 'test_*.py'
python3 -m unittest discover -s src/robot_simulation/tests -p 'test_*.py'
```

另一次独立工作空间验证记录（2026 年 10 月 13 日，与首页截图来自不同轮次）显示，从空构建目录编译成功，导航75项、YOLO 2项和场景30项测试通过。整轮运行完成14个航点，识别14名社区人员、2名非社区人员，三块车牌正确。第二处红灯停车后恢复行驶。

人物数量按任务帧累加，同帧跨类别高重叠框由NMS过滤，未使用跨航点身份追踪。当前定位和位姿驱动用于Gazebo仿真，实车需接入真实传感器及底盘反馈。全场建图质量与新地图贯通另行验证。

## 退出与资源说明

任务仍运行时，先在窗口4按Ctrl+C，再依次退出导航、视觉和仿真。导航退出后等待轨迹保存完成。只关闭Gazebo图形窗口可能留下gzserver。RViz显示调整可保存.rviz配置，场景模型位置不随意拖动或保存到world。

模型制作脚本需要的Blender等工具不属于巡检运行依赖。第三方LICENSE及模型SOURCE.md保留各自来源和使用条件。
