// A switchable fixture for the simulator. Only the physics thread changes joints.
#include <atomic>
#include <cmath>
#include <gz/msgs/double.pb.h>
#include <sstream>
#include <mutex>
#include <vector>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/int32.pb.h>
#include <gz/msgs/stringmsg.pb.h>

using namespace gz::sim;
class TireGrip : public System, public ISystemPreUpdate {
  std::atomic<int> command{-1};
  int held = 0;
  // Retaining clips engage only on a released, verified layer.
  std::vector<Entity> clips;
  Entity hinge = kNullEntity;
  Entity joint = kNullEntity;
  gz::transport::Node bus;
  gz::transport::Node::Publisher feedback, tilt, retained;

  std::mutex layoutMutex;
  std::vector<gz::math::Pose3d> layout;

  void Reset(const gz::msgs::StringMsg &msg) {
    std::istringstream input(msg.data());
    std::vector<gz::math::Pose3d> next;
    double x, y, z;
    while (input >> x >> y >> z) {
      if (next.size() >= 5 || !(x >= -.34 && x <= .58 && y >= -.61 &&
          y <= -.29 && z >= .065 && z <= .25)) return;
      next.emplace_back(x, y, z, 0, 0, std::atan2(y, x));
    }
    std::lock_guard<std::mutex> lock(layoutMutex);
    layout.swap(next);
  }

  void Request(const gz::msgs::Int32 &msg) { command = msg.data(); }

public:
  TireGrip() {
    bus.Subscribe("/tire_layout", &TireGrip::Reset, this);
    bus.Subscribe("/grip", &TireGrip::Request, this);
    retained = bus.Advertise<gz::msgs::Int32>("/rack_count");
    tilt = bus.Advertise<gz::msgs::Double>("/tire_tilt");
    feedback = bus.Advertise<gz::msgs::StringMsg>("/tires");
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (!hinge) {
      auto panda = ecm.EntityByComponents(components::Model(), components::Name("panda"));
      if (!panda) return;
      hinge = Model(panda).JointByName(ecm, "rim_hinge");
      if (!hinge) return;
      Joint(hinge).EnablePositionCheck(ecm);
      return;
    }
    // Only recenter the empty hinge. The tire pivots freely until release.
    Joint pivot(hinge);
    const auto q = pivot.Position(ecm);
    if (!q || q->empty()) return;
    pivot.SetForce(ecm, {held ? 0.0 : -1.5 * q->at(0)});
    if (info.iterations % 20) return;
    auto link = [&](std::string name, std::string part) {
      Entity model = ecm.EntityByComponents(components::Model(), components::Name(name));
      return model ? Model(model).LinkByName(ecm, part) : kNullEntity;
    };
    auto wrist = link("panda", "panda_link7");
    auto left = link("panda", "panda_leftfinger");
    auto right = link("panda", "panda_rightfinger");
    auto pin = link("panda", "rim_pin");
    if (!wrist || !left || !right || !pin) return;
    auto l = worldPose(left, ecm).Pos();
    auto r = worldPose(right, ecm).Pos();
    const auto span = l.Distance(r);
    int id = command.exchange(-1);
    if (held && span > .060) {
      ecm.RequestRemoveEntity(joint);
      held = 0;
    }
    std::vector<Model> models;
    for (int i = 1; i <= 5; ++i) {
      auto entity = ecm.EntityByComponents(components::Model(),
          components::Name("tire" + std::to_string(i)));
      if (!entity) break;
      models.emplace_back(entity);
    }
    std::vector<gz::math::Pose3d> next;
    {
      std::lock_guard<std::mutex> lock(layoutMutex);
      next.swap(layout);
    }
    // Move the entire batch in one physics step, after the last release.
    if (!held && id < 0 && !next.empty() && next.size() == models.size()) {
      if (!clips.empty()) {
        for (auto clip : clips) ecm.RequestRemoveEntity(clip);
        clips.clear();
        std::lock_guard<std::mutex> lock(layoutMutex);
        layout.swap(next);
        return;
      }
      for (size_t k = 0; k < models.size(); ++k) {
        models[k].SetWorldPoseCmd(ecm, next[k]);
      }
      return;
    }
    std::ostringstream out;
    for (int i = 1; i <= static_cast<int>(models.size()); ++i) {
      auto tire = models[i-1].LinkByName(ecm, "rubber");
      if (!tire) return;
      auto pos = worldPose(tire, ecm).Pos();
      out << ' ' << pos.X() << ' ' << pos.Y() << ' ' << pos.Z();
      if (!held && id == -10 - i && i + clips.size() == models.size() &&
          std::abs(pos.X() - .35) < .034 && std::abs(pos.Y() - .35) < .034 &&
          std::abs(pos.Z() - .065 - .04 * clips.size()) < .006) {
        auto base = link("station", "bench");
        if (base) {
          auto clip = ecm.CreateEntity();
          ecm.CreateComponent(clip, components::DetachableJoint({base, tire, "fixed"}));
          clips.push_back(clip);
        }
      }
      if (held == i) {
        const auto normal = worldPose(tire, ecm).Rot().RotateVector({0, 0, 1});
        gz::msgs::Double angle;
        angle.set_data(std::atan2(std::hypot(normal.X(), normal.Y()), normal.Z()) *
                       180.0 / GZ_PI);
        tilt.Publish(angle);
      }
      if (id == i && !held) {
        // The left finger is outside the tread, the right finger inside the bore.
        auto down = worldPose(wrist, ecm).Rot().RotateVector({0, 0, .100 - .0584});
        auto pinch = (l + r) * .5 + down;
        auto expected = pinch - (l - r).Normalized() * .140;
        if (span > .035 && span < .050 && expected.Distance(pos) < .006 &&
            (l + down).Distance(pos) > .155 && (r + down).Distance(pos) < .125) {
          joint = ecm.CreateEntity();
          ecm.CreateComponent(joint, components::DetachableJoint({pin, tire, "fixed"}));
          held = i;
        }
      }
    }
    gz::msgs::StringMsg msg;
    msg.set_data(std::to_string(held) + out.str());
    feedback.Publish(msg);
    gz::msgs::Int32 count;
    count.set_data(clips.size());
    retained.Publish(count);
  }
};
GZ_ADD_PLUGIN(TireGrip, System, ISystemPreUpdate)
