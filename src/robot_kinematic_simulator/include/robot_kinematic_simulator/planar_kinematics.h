#ifndef ROBOT_KINEMATIC_SIMULATOR_PLANAR_KINEMATICS_H
#define ROBOT_KINEMATIC_SIMULATOR_PLANAR_KINEMATICS_H

#include <cmath>

namespace robot_kinematic_simulator
{
struct PlanarPose
{
  double x;
  double y;
  double yaw;
};

// 平面差速运动使用纵向线速度与偏航角速度，不积分横向速度。
// 按圆弧解析式更新位姿，减少数值积分步长带来的轨迹误差。
inline PlanarPose Integrate(const PlanarPose &pose, double linear, double angular, double dt)
{
  if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(linear) || !std::isfinite(angular)) {
    return pose;
  }
  const double angle = angular * dt;
  const double half = angle * 0.5;
  const double sinc = std::abs(half) < 1e-8 ? 1.0 - half * half / 6.0 : std::sin(half) / half;
  const double distance = linear * dt * sinc;
  return {pose.x + distance * std::cos(pose.yaw + half),
    pose.y + distance * std::sin(pose.yaw + half),
    std::atan2(std::sin(pose.yaw + angle), std::cos(pose.yaw + angle))};
}
}  // namespace robot_kinematic_simulator
#endif
