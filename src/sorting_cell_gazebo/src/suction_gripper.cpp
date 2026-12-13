#include <gz/msgs/boolean.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <gz/math/Pose3.hh>
#include <gz/math/Rand.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <string>

namespace sorting_cell_gazebo
{

// Suction gripper for boxes and cylinders.
//
// While the suction is on, it holds the first object whose top or bottom face
// meets the cup. The cup has to be close, aligned and fully inside the face.
// It holds the object with a fixed joint until the suction is turned off.
//
// Gazebo's own DetachableJoint system is not enough here, because it only works
// with one object chosen beforehand and attaches it from any distance.
//
// Topics (gz.msgs.Boolean):
//   /suction/enable    turns the suction on or off
//   /suction/attached  whether an object is held
//
// Parameters:
//   <link>          link that carries the gripper
//   <tip_offset>    distance from the link origin to the cup, along z
//   <cup_radius>    meters
//   <max_gap>       largest distance to the face that still seals, in meters
//   <failure_rate>  share of activations that do not seal, from 0 to 1. Used to
//                   test how the robot recovers.
class SuctionGripper : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    robot_ = entity;
    const auto link_name = sdf->Get<std::string>("link", "").first;
    link_ = gz::sim::Model(entity).LinkByName(ecm, link_name);
    if (link_ == gz::sim::kNullEntity) {
      gzerr << "SuctionGripper: link [" << link_name << "] not found" << std::endl;
      return;
    }
    tip_offset_ = sdf->Get<double>("tip_offset", tip_offset_).first;
    cup_radius_ = sdf->Get<double>("cup_radius", cup_radius_).first;
    max_gap_ = sdf->Get<double>("max_gap", max_gap_).first;
    failure_rate_ = sdf->Get<double>("failure_rate", failure_rate_).first;

    node_.Subscribe("/suction/enable", &SuctionGripper::OnEnable, this);
    publisher_ = node_.Advertise<gz::msgs::Boolean>("/suction/attached");
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (link_ == gz::sim::kNullEntity || info.paused) {
      return;
    }

    const bool enabled = enable_requested_;
    if (enabled && !enabled_) {
      seal_fails_ = gz::math::Rand::DblUniform(0.0, 1.0) < failure_rate_;
    }
    enabled_ = enabled;

    // The held object may also have been removed from the simulation.
    if (joint_ != gz::sim::kNullEntity && (!enabled_ || !ecm.HasEntity(held_link_))) {
      ecm.RequestRemoveEntity(joint_);
      joint_ = gz::sim::kNullEntity;
      held_link_ = gz::sim::kNullEntity;
    }
    if (joint_ == gz::sim::kNullEntity && enabled_ && !seal_fails_) {
      held_link_ = FindObject(ecm);
      if (held_link_ != gz::sim::kNullEntity) {
        joint_ = ecm.CreateEntity();
        ecm.CreateComponent(
          joint_, gz::sim::components::DetachableJoint({link_, held_link_, "fixed"}));
      }
    }

    if (info.simTime - last_publish_ >= std::chrono::milliseconds(20)) {
      last_publish_ = info.simTime;
      gz::msgs::Boolean message;
      message.set_data(joint_ != gz::sim::kNullEntity);
      publisher_.Publish(message);
    }
  }

private:
  void OnEnable(const gz::msgs::Boolean & message) { enable_requested_ = message.data(); }

  // Link of the object sealed by the cup, or kNullEntity.
  gz::sim::Entity FindObject(const gz::sim::EntityComponentManager & ecm) const
  {
    const gz::math::Pose3d tip =
      gz::sim::worldPose(link_, ecm) * gz::math::Pose3d(0, 0, tip_offset_, 0, 0, 0);
    gz::sim::Entity found = gz::sim::kNullEntity;
    ecm.Each<
      gz::sim::components::Collision, gz::sim::components::Geometry,
      gz::sim::components::ParentEntity>(
      [&](
        const gz::sim::Entity & collision, const gz::sim::components::Collision *,
        const gz::sim::components::Geometry * geometry,
        const gz::sim::components::ParentEntity * link) {
        const gz::sim::Entity model = gz::sim::topLevelModel(collision, ecm);
        const auto * is_static = ecm.Component<gz::sim::components::Static>(model);
        if (model == robot_ || (is_static && is_static->Data())) {
          return true;
        }
        const gz::math::Pose3d tip_in_object = gz::sim::worldPose(collision, ecm).Inverse() * tip;
        if (!Seals(geometry->Data(), tip_in_object)) {
          return true;
        }
        found = link->Data();
        return false;  // Stop searching.
      });
    return found;
  }

  // Whether the cup seals against the top or bottom face of the shape.
  bool Seals(const sdf::Geometry & geometry, const gz::math::Pose3d & tip) const
  {
    const double x = std::abs(tip.Pos().X());
    const double y = std::abs(tip.Pos().Y());
    double half_height;
    bool inside_face;
    if (const auto * box = geometry.BoxShape()) {
      half_height = box->Size().Z() / 2;
      inside_face =
        x + cup_radius_ <= box->Size().X() / 2 && y + cup_radius_ <= box->Size().Y() / 2;
    } else if (const auto * cylinder = geometry.CylinderShape()) {
      half_height = cylinder->Length() / 2;
      inside_face = std::hypot(x, y) + cup_radius_ <= cylinder->Radius();
    } else {
      return false;
    }

    // The cup points along its z axis, which must go into the face.
    const double side = tip.Pos().Z() > 0 ? 1.0 : -1.0;
    const double alignment = -side * tip.Rot().RotateVector(gz::math::Vector3d::UnitZ).Z();
    const double gap = std::abs(tip.Pos().Z()) - half_height;
    return inside_face && alignment > 0.99 && std::abs(gap) <= max_gap_;
  }

  gz::sim::Entity robot_{gz::sim::kNullEntity};
  gz::sim::Entity link_{gz::sim::kNullEntity};
  gz::sim::Entity held_link_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};

  double tip_offset_{0.0};
  double cup_radius_{0.01};
  double max_gap_{0.003};
  double failure_rate_{0.0};

  std::atomic<bool> enable_requested_{false};  // Written by the transport thread.
  bool enabled_{false};
  bool seal_fails_{false};
  std::chrono::steady_clock::duration last_publish_{0};

  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_;
};

}  // namespace sorting_cell_gazebo

GZ_ADD_PLUGIN(
  sorting_cell_gazebo::SuctionGripper, gz::sim::System,
  sorting_cell_gazebo::SuctionGripper::ISystemConfigure,
  sorting_cell_gazebo::SuctionGripper::ISystemPreUpdate)
