cmake_minimum_required(VERSION 2.8.3)
project(robot_simulation)

## 需要 C++11 时可启用下方选项；ROS Kinetic 及后续版本支持该标准。
# add_compile_options(-std=c++11)

## 载入 catkin 构建接口及本功能包所需的 ROS 依赖。
## COMPONENTS 指定本包需要查找的 catkin 组件；
## 例如 xyz 会通过 find_package(catkin REQUIRED COMPONENTS xyz) 引入。
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  tf
)
find_package(gazebo REQUIRED)

## 系统库按照 CMake 的 find_package 约定单独查找。
# find_package(Boost REQUIRED COMPONENTS system)


## 包内存在 setup.py 时可启用 catkin_python_setup，
## 由它安装 setup.py 声明的 Python 模块和脚本。
## Python 安装方式见：http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## ROS 自定义消息、服务与动作的生成配置。
################################################

## 本包定义自有通信类型时，需同时设置清单依赖和构建规则。
## 配置关系如下：
## MSG_DEP_SET 表示自定义接口引用的消息包集合，
## 常见依赖包括 std_msgs、actionlib_msgs 等。
## package.xml 的对应依赖：
## 生成阶段声明 message_generation 的 build_depend。
## 被引用的消息包同时列入 build_depend 和 exec_depend。
## MSG_DEP_SET 非空时仍应核对运行阶段的依赖，
## 确保生成后的消息接口能够被其他节点导入。
## 运行阶段声明 message_runtime 的 exec_depend。
## CMakeLists.txt 的对应规则：
## 在 find_package 的组件列表中加入 message_generation
## 以及 MSG_DEP_SET 中的消息包。
## 在 catkin_package 的 CATKIN_DEPENDS 中导出 message_runtime
## 和接口使用的 catkin 消息依赖。
## 按接口类型启用所需的 add_*_files 段，
## 逐个列出需要生成的 .msg、.srv 或 .action 文件。
## 启用 generate_messages 以生成语言绑定，
## 其 DEPENDENCIES 应覆盖 MSG_DEP_SET 中的所有包。

## 注册 msg 目录中的消息定义。
# add_message_files(
# #   Message1.msg
# #   Message2.msg
# )

# 注册 srv 目录内的服务接口定义。
# add_service_files(
#   # Service1.srv
#   # Service2.srv
# )

## 注册 action 目录中的动作定义。
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## 生成接口语言绑定，并关联声明的消息依赖。
generate_messages(
  DEPENDENCIES
  std_msgs  # 此处可追加接口引用的其他消息包。
)

################################################
## dynamic_reconfigure 参数代码生成配置。
################################################

## 启用动态参数时，除 cfg 文件外还需补齐以下依赖：
## 配置关系如下：
## package.xml 的对应依赖：
## 在 package.xml 中为 dynamic_reconfigure 声明构建和运行依赖。
## CMakeLists.txt 的对应规则：
## 把 dynamic_reconfigure 加入 find_package 的组件列表。
## 以及 MSG_DEP_SET 中的消息包。
## 启用下方 generate_dynamic_reconfigure_options 段，
## 列出需要处理的全部 .cfg 文件。

## 根据 cfg 目录的定义生成动态配置接口。
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## 向依赖此功能包的工程导出构建信息。
###################################
## catkin_package 负责生成供其他功能包使用的 CMake 配置。
## 按本包实际提供的接口选择导出项。
## INCLUDE_DIRS：供其他包包含的头文件目录。
## LIBRARIES：下游工程需要链接的本包库。
## CATKIN_DEPENDS：导出接口依赖的 catkin 包。
## DEPENDS：导出接口依赖的系统库。
catkin_package(
#  INCLUDE_DIRS include
 LIBRARIES traffic_light_controller
 CATKIN_DEPENDS message_runtime 
)

###########
## 编译目标与依赖关系。
###########

## 补充编译器搜索头文件的目录。
## 优先排列本功能包目录，再列外部依赖目录。
include_directories(
 include
 ${catkin_INCLUDE_DIRS}
 ${GAZEBO_INCLUDE_DIRS}
)

link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(traffic_light_controller SHARED src/traffic_light_controller.cpp)
set_target_properties(traffic_light_controller PROPERTIES
  COMPILE_FLAGS "${GAZEBO_CXX_FLAGS} -std=c++11")
target_link_libraries(traffic_light_controller ${GAZEBO_LIBRARIES})


## 声明本包需要编译的 C++ 库。
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/bingda_tutorials.cpp
# )

## 设置库目标在构建之前必须完成的生成任务。
## 依赖生成代码的库应先等待接口生成结束，
## 包括消息绑定和动态参数生成任务。
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## 声明 C++ 节点对应的可执行目标。
## catkin_make 会把工作空间中的包放在同一构建上下文中，
## 使用包名前缀有助于避免不同包的目标重名。
# add_executable(${PROJECT_NAME}_node src/bingda_tutorials_node.cpp)

## 按需为可执行文件设置较短的输出名称。
## 构建目标可以保留包名前缀，
## 通过输出名称控制 rosrun 实际使用的文件名。
## 示例：将 someones_pkg_node 的输出名称设为 node。
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## 设置可执行目标对生成接口的构建依赖。
## 处理方式与上面的库目标一致。
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## 为目标指定需要链接的 catkin 库或系统库。
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )

#############
## 安装目标及配套资源。
#############

# 安装位置使用 catkin 提供的 DESTINATION 变量。
# 目录变量说明：http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## 登记 Python 等可直接执行的脚本。
## 此处可按脚本用途选择安装目录。
# install(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## 登记需要安装的节点和库目标。
# install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )
install(TARGETS traffic_light_controller
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY
  models/traffic_light
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/models
)


## 将公开的 C++ 头文件放入包的安装目录。
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## 登记 launch、配置文件和其他运行资源。
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

#############
## 测试目标的构建入口。
#############

## 声明 gtest 测试并链接它使用的库。
# catkin_add_gtest(${PROJECT_NAME}-test test/test_bingda_tutorials.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

# 按需加入 Python nosetests 的目录。
# 这里保留未启用的 nosetests 构建示例。
# add_executable(tutorials_talker src/tutorials_talker.cpp)
# target_link_libraries(tutorials_talker ${catkin_LIBRARIES})
# # add_dependencies(tutorials_talker bingda_tutorials_generate_messages_cpp)

# add_executable(tutorials_listener src/tutorials_listener.cpp)
# target_link_libraries(tutorials_listener ${catkin_LIBRARIES})
# # add_dependencies(tutorials_listener bingda_tutorials_generate_messages_cpp)

# add_executable(tutorials_msg_pub src/tutorials_msg_pub.cpp)
# target_link_libraries(tutorials_msg_pub ${catkin_LIBRARIES})
# add_dependencies(tutorials_msg_pub bingda_tutorials_generate_messages_cpp)

# add_executable(tutorials_msg_sub src/tutorials_msg_sub.cpp)
# target_link_libraries(tutorials_msg_sub ${catkin_LIBRARIES})
# add_dependencies(tutorials_msg_sub bingda_tutorials_generate_messages_cpp)

# add_executable(tutorials_add_two_ints_server src/tutorials_add_two_ints_server.cpp)
# target_link_libraries(tutorials_add_two_ints_server ${catkin_LIBRARIES})
# add_dependencies(tutorials_add_two_ints_server bingda_tutorials_generate_messages_cpp)

# add_executable(tutorials_add_two_ints_client src/tutorials_add_two_ints_client.cpp)
# target_link_libraries(tutorials_add_two_ints_client ${catkin_LIBRARIES})
# add_dependencies(tutorials_add_two_ints_client bingda_tutorials_generate_messages_cpp)

# add_executable(tutorials_tf_transform src/tutorials_tf_transform.cpp)
# target_link_libraries(tutorials_tf_transform ${catkin_LIBRARIES})
# add_dependencies(tutorials_tf_transform bingda_tutorials_generate_messages_cpp)
