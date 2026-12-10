#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <gz/math/Pose3.hh>
#include <gz/msgs/convert/Pose.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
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
using Duration = std::chrono::steady_clock::duration;
using namespace std::chrono_literals;

class ContactLatch : public sim::System, public sim::ISystemConfigure,
                     public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 sim::EntityComponentManager &, sim::EventManager &) override {
    robot = sim::Model(entity);
    transport.Subscribe("/latch/request", &ContactLatch::Request, this);
    status = transport.Advertise<gz::msgs::Boolean>("/latch/engaged");
    contact = transport.Advertise<gz::msgs::Boolean>("/latch/carrier_contact");
    relativePose = transport.Advertise<gz::msgs::Pose>("/latch/wrist_to_carrier");
    worldPose = transport.Advertise<gz::msgs::Pose>("/latch/carrier_pose");
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const int request = pending.exchange(0);
    if (info.simTime < last) Release(ecm);
    if (request == 0 && info.simTime >= last && info.simTime - last < 50ms) return;
    last = info.simTime;
    if (request < 0) Release(ecm);
    if (!ecm.HasEntity(pad) || !ecm.HasEntity(surface)) {
      palm = robot.LinkByName(ecm, "right_wrist_pitch_link");
      const auto carrier = ecm.EntityByComponents(comp::Model(), comp::Name("sample_carrier"));
      body = sim::Model(carrier).LinkByName(ecm, "body");
      surface = ecm.EntityByComponents(comp::Collision(), comp::ParentEntity(body));
      pad = ecm.EntityByComponents(comp::Collision(), comp::ParentEntity(palm));
    }
    bool touching = false;
    const auto *contacts = ecm.Component<comp::ContactSensorData>(pad);
    if (ecm.HasEntity(surface) && contacts) {
      for (const auto &hit : contacts->Data().contact()) {
        const auto a = hit.collision1().id(), b = hit.collision2().id();
        if ((a == pad && b == surface) || (a == surface && b == pad)) {
          touching = true;
          break;
        }
      }
    }
    PublishBool(contact, touching);
    bool retained = false;
    if (ecm.HasEntity(palm) && ecm.HasEntity(body)) {
      const auto object = sim::worldPose(body, ecm);
      const auto relative = sim::worldPose(palm, ecm).Inverse() * object;
      if (request > 0 && joint == sim::kNullEntity && touching) {
        joint = ecm.CreateEntity();
        ecm.CreateComponent(joint, comp::DetachableJoint({palm, body, "fixed"}));
        atContact = relative;
        attachedAt = info.simTime;
      }
      if (joint != sim::kNullEntity) {
        const auto drift = atContact.Inverse() * relative;
        // A joint entity can exist before physics accepts the constraint.
        if (!ecm.HasEntity(joint) || drift.Pos().Length() > .020 ||
            std::abs(drift.Rot().W()) < std::cos(.12)) {
          Release(ecm);
        } else if (info.simTime - attachedAt >= 100ms) {
          retained = true;
          PublishPose(relativePose, relative, "right_wrist_pitch_link", info.simTime);
          PublishPose(worldPose, object, "sim_world", info.simTime);
        }
      }
    } else {
      Release(ecm);
    }
    PublishBool(status, retained);
  }

 private:
  void Request(const gz::msgs::Boolean &msg) { pending.store(msg.data() ? 1 : -1); }

  void Release(sim::EntityComponentManager &ecm) {
    if (joint != sim::kNullEntity && ecm.HasEntity(joint)) ecm.RequestRemoveEntity(joint);
    joint = sim::kNullEntity;
  }

  static void PublishBool(gz::transport::Node::Publisher &pub, bool value) {
    gz::msgs::Boolean msg;
    msg.set_data(value);
    pub.Publish(msg);
  }

  static void PublishPose(gz::transport::Node::Publisher &pub, const gz::math::Pose3d &pose,
                          const char *frame, Duration time) {
    gz::msgs::Pose msg;
    gz::msgs::Set(&msg, pose);
    auto *header = msg.mutable_header();
    const auto sec = std::chrono::duration_cast<std::chrono::seconds>(time);
    header->mutable_stamp()->set_sec(sec.count());
    header->mutable_stamp()->set_nsec(
        std::chrono::duration_cast<std::chrono::nanoseconds>(time-sec).count());
    auto *entry = header->add_data();
    entry->set_key("frame_id");
    entry->add_value(frame);
    pub.Publish(msg);
  }

  std::atomic<int> pending{0};
  sim::Entity joint{sim::kNullEntity}, palm{sim::kNullEntity}, body{sim::kNullEntity};
  sim::Entity surface{sim::kNullEntity}, pad{sim::kNullEntity};
  sim::Model robot{sim::kNullEntity};
  gz::math::Pose3d atContact;
  gz::transport::Node transport;
  gz::transport::Node::Publisher status, contact, relativePose, worldPose;
  Duration last{}, attachedAt{};
};
}
GZ_ADD_PLUGIN(athena::ContactLatch, gz::sim::System,
              athena::ContactLatch::ISystemConfigure, athena::ContactLatch::ISystemPreUpdate)
