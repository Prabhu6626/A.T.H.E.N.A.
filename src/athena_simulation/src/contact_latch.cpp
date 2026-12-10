#include <atomic>
#include <chrono>
#include <memory>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

namespace athena {
namespace sim = gz::sim;
namespace comp = sim::components;

// The command is consumed on one physics iteration. A missed contact cannot
// attach a carrier later when the operator is doing something else.
class ContactLatch : public sim::System, public sim::ISystemConfigure,
                     public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 sim::EntityComponentManager &, sim::EventManager &) override {
    robot = sim::Model(entity);
    transport.Subscribe("/latch/request", &ContactLatch::Request, this);
    status = transport.Advertise<gz::msgs::Boolean>("/latch/engaged");
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const int request = pending.exchange(0);
    if (request < 0 && joint != sim::kNullEntity) {
      ecm.RequestRemoveEntity(joint);
      joint = sim::kNullEntity;
    }
    if (request > 0 && joint == sim::kNullEntity) {
      const auto palm = robot.LinkByName(ecm, "right_wrist_pitch_link");
      const auto carrier = ecm.EntityByComponents(comp::Model(), comp::Name("sample_carrier"));
      const auto body = sim::Model(carrier).LinkByName(ecm, "body");
      const auto surface = ecm.EntityByComponents(comp::Collision(), comp::ParentEntity(body));
      const auto pad = ecm.EntityByComponents(comp::Collision(), comp::ParentEntity(palm));
      const auto *contacts = ecm.Component<comp::ContactSensorData>(pad);
      if (surface != sim::kNullEntity && contacts) {
        for (const auto &contact : contacts->Data().contact()) {
          if (contact.collision1().id() != surface && contact.collision2().id() != surface)
            continue;
          joint = ecm.CreateEntity();
          ecm.CreateComponent(joint, comp::DetachableJoint({palm, body, "fixed"}));
          break;
        }
      }
    }
    if (request || info.simTime - last >= std::chrono::milliseconds(100)) {
      gz::msgs::Boolean message;
      message.set_data(joint != sim::kNullEntity && ecm.HasEntity(joint));
      status.Publish(message);
      last = info.simTime;
    }
  }

 private:
  void Request(const gz::msgs::Boolean &msg) { pending.store(msg.data() ? 1 : -1); }
  std::atomic<int> pending{0};
  sim::Entity joint{sim::kNullEntity};
  sim::Model robot{sim::kNullEntity};
  gz::transport::Node transport;
  gz::transport::Node::Publisher status;
  std::chrono::steady_clock::duration last{};
};
}
GZ_ADD_PLUGIN(athena::ContactLatch, gz::sim::System,
              athena::ContactLatch::ISystemConfigure, athena::ContactLatch::ISystemPreUpdate)
