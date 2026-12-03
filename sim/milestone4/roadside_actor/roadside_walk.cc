#include <chrono>
#include <cmath>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Pose.hh>

namespace sly {
class RoadsideWalk final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
  gz::sim::Model model;
  gz::math::Pose3d anchor;
  std::chrono::steady_clock::duration last{};
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    model = gz::sim::Model(entity);
    anchor = ecm.Component<gz::sim::components::Pose>(entity)->Data();
  }
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || (info.simTime >= last && info.simTime-last < std::chrono::milliseconds(40))) return;
    const double t=std::chrono::duration<double>(info.simTime).count();
    auto pose=anchor;
    // 0.8 m each side of a fixed sidewalk anchor. Never enters the driving lane.
    pose.Pos().Y() += .8*std::sin(2*3.141592653589793*t/12.);
    model.SetWorldPoseCmd(ecm,pose);
    last=info.simTime;
  }
};
}
GZ_ADD_PLUGIN(sly::RoadsideWalk, gz::sim::System, sly::RoadsideWalk::ISystemConfigure,
              sly::RoadsideWalk::ISystemPreUpdate)

