#include <array>
#include <cmath>
#include <functional>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>

namespace gazebo
{
// 灯箱插件依据仿真时间选择当前亮灯颜色，
// 再经 Gazebo transport 发布灯面材质更新。
// 切换由插件自身完成，不使用 ROS 定时器或系统时间。
class TrafficLightController : public ModelPlugin
{
  public: void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    // 记录灯箱模型及 body 连杆，
    // 随后从该连杆的 Visuals 列表取得各灯面的完整名称。
    this->model = model;
    this->link = model->GetLink("body");
    if (!this->link)
    {
      gzerr << "[traffic_light] Missing body link\n";
      return;
    }

    // 读取 SDF 配置的亮灯时长，颜色数组顺序固定为：
    // 红、绿、黄分别对应 0、1、2；默认时长相加为 28 秒。
    this->durations = {{
      this->Duration(sdf, "red_duration", 10.0),
      this->Duration(sdf, "green_duration", 15.0),
      this->Duration(sdf, "yellow_duration", 3.0)
    }};

    // 通过世界的 ~/visual 话题发送 msgs::Visual，
    // 使已加载模型更新外观，无需再次生成灯箱。
    this->node.reset(new transport::Node());
    this->node->Init(model->GetWorld()->Name());
    this->visualPub = this->node->Advertise<msgs::Visual>("~/visual");
    // 周期进度读取 Gazebo 仿真时钟，
    // 与场景的暂停和时间重置保持一致。
    this->cycleStart = model->GetWorld()->SimTime();
    this->updateConnection = event::Events::ConnectWorldUpdateBegin(
        std::bind(&TrafficLightController::OnUpdate, this, std::placeholders::_1));
  }

  // 持续时间必须为有限正数，缺失或非法配置使用默认值，
  // 避免零周期、负数或 NaN 进入切灯计算。
  private: double Duration(sdf::ElementPtr sdf, const std::string &name,
                           double fallback)
  {
    if (!sdf->HasElement(name))
      return fallback;
    const double value = sdf->Get<double>(name);
    if (!std::isfinite(value) || value <= 0.0)
    {
      gzerr << "[traffic_light] Invalid " << name << ", using "
            << fallback << " seconds\n";
      return fallback;
    }
    return value;
  }

  // 模型入场后灯面可能尚未注册，
  // 未解析成功时由后续 OnUpdate 再次查找。
  private: bool ResolveVisuals()
  {
    // 按 visual 名称末尾匹配三盏灯，
    // 不依赖 traffic_light 各实例的具体前缀。
    const std::array<std::string, 3> suffixes = {{
      "::red_lamp", "::green_lamp", "::yellow_lamp"
    }};
    for (std::size_t i = 0; i < suffixes.size(); ++i)
    {
      bool found = false;
      for (const auto &entry : this->link->Visuals())
      {
        const std::string &name = entry.second.name();
        if (name.size() >= suffixes[i].size() &&
            name.compare(name.size() - suffixes[i].size(),
                         suffixes[i].size(), suffixes[i]) == 0)
        {
          this->visuals[i] = entry.second;
          found = true;
          break;
        }
      }
      if (!found)
      {
        if (!this->warnedMissing)
        {
          gzerr << "[traffic_light] Waiting for visual " << suffixes[i]
                << " in " << this->link->GetScopedName() << "\n";
          this->warnedMissing = true;
        }
        return false;
      }
    }
    this->visualsReady = true;
    gzmsg << "[traffic_light] Visuals ready for " << this->model->GetName()
          << "\n";
    return true;
  }

  // 每个仿真步检查灯色，切换时立即发布外观更新；
  // 颜色未变时每秒补发一次当前状态，
  // 让后连接的客户端也能显示正确灯面。
  private: void OnUpdate(const common::UpdateInfo &info)
  {
    if (!this->visualsReady && !this->ResolveVisuals())
      return;

    // 发现仿真时间回退时重设周期起点，
    // 防止负的经过时间扰乱亮灯顺序。
    if (info.simTime < this->cycleStart)
    {
      this->cycleStart = info.simTime;
      this->published = false;
    }

    // 用 fmod 把经过时间映射到当前周期，
    // 再按红、绿、黄各自时长选择当前数组下标。
    const double elapsed = (info.simTime - this->cycleStart).Double();
    const double cycle = this->durations[0] + this->durations[1] +
                         this->durations[2];
    const double phase = std::fmod(elapsed, cycle);
    const std::size_t next = phase < this->durations[0] ? 0 :
        (phase < this->durations[0] + this->durations[1] ? 1 : 2);
    const bool changed = !this->published || next != this->active;
    if (!changed && (info.simTime - this->lastPublish).Double() < 1.0)
      return;

    // 三个灯面分别配置亮灯或暗灯材质，
    // 补发消息同样包含完整的灯面外观信息。
    this->active = next;
    const char *materials[] = {"Red", "Green", "Yellow"};
    for (std::size_t i = 0; i < this->visuals.size(); ++i)
    {
      msgs::Visual visual = this->visuals[i];
      visual.mutable_material()->mutable_script()->set_name(
          std::string("TrafficLight/") + materials[i] +
          (i == this->active ? "On" : "Dark"));
      visual.set_transparency(0.0);
      this->visualPub->Publish(visual);
    }
    // 仅在状态改变时记录日志，避免逐帧重复输出。
    if (changed)
    {
      const char *states[] = {"red", "green", "yellow"};
      gzmsg << "[traffic_light] " << this->model->GetName() << " state="
            << states[this->active] << " sim_time=" << info.simTime.Double()
            << "\n";
    }
    this->lastPublish = info.simTime;
    this->published = true;
  }

  // 灯箱实体及承载灯面的连杆引用。
  private: physics::ModelPtr model;
  private: physics::LinkPtr link;
  // 材质发布通道与仿真步更新事件连接。
  private: transport::NodePtr node;
  private: transport::PublisherPtr visualPub;
  private: event::ConnectionPtr updateConnection;
  // 按红、绿、黄排列的灯面消息和亮灯时长。
  private: std::array<msgs::Visual, 3> visuals;
  private: std::array<double, 3> durations;
  // 保存仿真周期起点与上次材质发布时刻。
  private: common::Time cycleStart;
  private: common::Time lastPublish;
  // active 表示亮灯索引，published 标记是否已发送初始外观。
  private: std::size_t active = 0;
  private: bool published = false;
  // 灯面解析失败后继续重试，重复的提示只输出一次。
  private: bool visualsReady = false;
  private: bool warnedMissing = false;
};

GZ_REGISTER_MODEL_PLUGIN(TrafficLightController)
}
