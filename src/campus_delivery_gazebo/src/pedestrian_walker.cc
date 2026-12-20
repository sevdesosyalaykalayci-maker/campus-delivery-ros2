// Copyright 2026 campus-delivery-ros2 contributors
// SPDX-License-Identifier: Apache-2.0
//
// PedestrianWalker: a walking student for the South Campus world (Görev 1).
//
// Attach it to an <actor> (launch/pedestrians.launch.py does).  The actor walks its
// <waypoints> there and back forever at <speed> m/s; the walking animation advances with
// the distance walked, so the feet do not slide.  Same behaviour as Görev 3's
// pedestrian_sim (campus_delivery_navigation), which it replaces:
//   * attentive (default): waits while a robot is closer than <stop_distance> to the point
//     <look_ahead> m in front of the pedestrian,
//   * inattentive (looking at the phone): walks on; stops only when the next step would put
//     its body (<radius>) inside a robot's collision box, because actors have no collision
//     and would otherwise walk through the robot.  A step away from the robot is always
//     allowed: a robot that drove up to a standing pedestrian would otherwise pin it, and
//     both would stand there for ever (3 tours rehearsal, 2026-12-20).
// Unlike pedestrian_sim, a pedestrian kept waiting for more than <max_wait> s (default 8)
// turns back and walks its route the other way: otherwise a waiting pedestrian and a robot
// waiting for it block each other for ever (seen on the depot road, 2026-12-17).
// Robot boxes come from the robots' own collision shapes (models named in <robots>), so a
// new robot design needs no change here.  Actors are visual only: LiDARs and cameras see
// them, physics does not.
//
// The pedestrian whose name sorts first also publishes all walkers' poses as gz.msgs.Pose_V
// on <topic> (default /pedestrians/poses, header frame_id <frame_id>, default "map"; the
// world frame is the map frame), bridged to geometry_msgs/PoseArray for nav_metrics.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>

namespace campus_delivery_gazebo
{
namespace sim = gz::sim;
namespace components = gz::sim::components;
using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector2d;
using gz::math::Vector3d;

namespace
{
template<typename T>
T Param(const std::shared_ptr<const sdf::Element> & sdf, const std::string & key, T def)
{
  return sdf->HasElement(key) ? sdf->Get<T>(key) : def;
}

double Seconds(const std::chrono::steady_clock::duration & d)
{
  return std::chrono::duration<double>(d).count();
}
}  // namespace

struct Robot
{
  std::string name;
  sim::Entity entity{sim::kNullEntity};
  double min_x{0.0}, max_x{0.0}, min_y{0.0}, max_y{0.0};   // collision box, model frame
  bool ready{false};
};

class PedestrianWalker
  : public sim::System,
  public sim::ISystemConfigure,
  public sim::ISystemPreUpdate,
  public sim::ISystemPostUpdate
{
public:
  void Configure(
    const sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    sim::EntityComponentManager & ecm, sim::EventManager &) override
  {
    actor_ = entity;
    auto actor = ecm.Component<components::Actor>(entity);
    if (!actor) {
      gzerr << "PedestrianWalker: entity [" << entity << "] is not an actor\n";
      return;
    }
    name_ = actor->Data().Name();

    std::istringstream in(Param<std::string>(sdf, "waypoints", ""));
    double x, y;
    while (in >> x >> y) {
      points_.emplace_back(x, y);
    }
    if (points_.empty()) {
      gzerr << "PedestrianWalker [" << name_ << "]: no <waypoints>\n";
      return;
    }
    speed_ = Param<double>(sdf, "speed", 1.0);
    attentive_ = Param<bool>(sdf, "attentive", true);
    radius_ = Param<double>(sdf, "radius", 0.25);
    stop_distance_ = Param<double>(sdf, "stop_distance", 1.2);
    look_ahead_ = Param<double>(sdf, "look_ahead", 0.8);
    max_wait_ = Param<double>(sdf, "max_wait", 8.0);
    anim_per_metre_ = Param<double>(sdf, "animation_x_vel", 4.58837);
    frame_id_ = Param<std::string>(sdf, "frame_id", "map");
    period_ = 1.0 / std::max(1.0, Param<double>(sdf, "rate", 10.0));
    std::istringstream robots(Param<std::string>(sdf, "robots", "heavy agile"));
    for (std::string r; robots >> r; ) {
      robots_.push_back(Robot{r});
    }
    BuildRoute();

    // Animation driven by this system (as gz-sim's FollowActor does): the trajectory pose
    // carries x, y and yaw; the actor pose keeps only the height of its root (torso).
    if (actor->Data().AnimationCount() < 1) {
      gzerr << "PedestrianWalker [" << name_ << "]: actor has no animation\n";
      return;
    }
    const std::string anim = actor->Data().AnimationByIndex(0)->Name();
    if (auto c = ecm.Component<components::AnimationName>(entity)) {
      *c = components::AnimationName(anim);
    } else {
      ecm.CreateComponent(entity, components::AnimationName(anim));
    }
    ecm.SetChanged(entity, components::AnimationName::typeId, sim::ComponentState::OneTimeChange);
    if (!ecm.Component<components::AnimationTime>(entity)) {
      ecm.CreateComponent(entity, components::AnimationTime());
    }
    double z = 1.0;
    if (auto c = ecm.Component<components::Pose>(entity)) {
      z = c->Data().Pos().Z();
      *c = components::Pose(Pose3d(0, 0, z, 0, 0, 0));
    } else {
      ecm.CreateComponent(entity, components::Pose(Pose3d(0, 0, z, 0, 0, 0)));
    }
    if (auto c = ecm.Component<components::TrajectoryPose>(entity)) {
      *c = components::TrajectoryPose(At(0.0));
    } else {
      ecm.CreateComponent(entity, components::TrajectoryPose(At(0.0)));
    }
    publisher_ = node_.Advertise<gz::msgs::Pose_V>(Param<std::string>(
        sdf, "topic", "/pedestrians/poses"));
    ok_ = true;
  }

  void PreUpdate(const sim::UpdateInfo & info, sim::EntityComponentManager & ecm) override
  {
    if (!ok_ || info.paused) {
      return;
    }
    if (!started_) {
      // The create service writes the spawn pose after Configure; the actor pose must keep
      // only the root height, or x/y would count twice (pose * trajectory pose).
      if (auto c = ecm.Component<components::Pose>(actor_)) {
        *c = components::Pose(Pose3d(0, 0, c->Data().Pos().Z(), 0, 0, 0));
        ecm.SetChanged(actor_, components::Pose::typeId, sim::ComponentState::OneTimeChange);
      }
      started_ = true;
      last_update_ = info.simTime;
      return;
    }
    const double dt = std::clamp(Seconds(info.simTime - last_update_), 0.0, 0.5);
    last_update_ = info.simTime;
    FindRobots(ecm);

    const Pose3d now = Facing(At(s_));
    const double step = speed_ * dt;
    const Pose3d next = Facing(At(s_ + dir_ * step));
    const double yaw = now.Rot().Yaw();
    const Vector2d ahead(now.Pos().X() + look_ahead_ * std::cos(yaw),
      now.Pos().Y() + look_ahead_ * std::sin(yaw));
    if (step <= 0.0) {
      return;
    }
    if (!MayStep(now.Pos(), next.Pos(), ahead, ecm)) {
      waited_ += dt;                // stand still (the animation pauses too) ...
      if (waited_ > max_wait_) {    // ... but not for ever: turn back
        dir_ = -dir_;
        waited_ = 0.0;
        if (auto traj = ecm.Component<components::TrajectoryPose>(actor_)) {
          *traj = components::TrajectoryPose(Facing(At(s_)));
          ecm.SetChanged(actor_, components::TrajectoryPose::typeId,
            sim::ComponentState::OneTimeChange);
        }
      }
      return;
    }
    waited_ = 0.0;
    const double len = length_ > 0.0 ? length_ : 1.0;
    s_ = std::fmod(std::fmod(s_ + dir_ * step, len) + len, len);

    auto traj = ecm.Component<components::TrajectoryPose>(actor_);
    auto anim = ecm.Component<components::AnimationTime>(actor_);
    if (!traj || !anim) {
      return;
    }
    *traj = components::TrajectoryPose(next);
    ecm.SetChanged(actor_, components::TrajectoryPose::typeId,
      sim::ComponentState::OneTimeChange);
    *anim = components::AnimationTime(anim->Data() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(step * anim_per_metre_)));
    ecm.SetChanged(actor_, components::AnimationTime::typeId,
      sim::ComponentState::OneTimeChange);
  }

  void PostUpdate(const sim::UpdateInfo & info, const sim::EntityComponentManager & ecm) override
  {
    if (!ok_ || Seconds(info.simTime - last_publish_) < period_) {
      return;
    }
    last_publish_ = info.simTime;
    // every walker has a TrajectoryPose; the one whose name sorts first publishes them all
    std::vector<std::pair<std::string, Pose3d>> walkers;
    ecm.Each<components::Actor, components::Name, components::TrajectoryPose>(
      [&](const sim::Entity &, const components::Actor *, const components::Name * n,
      const components::TrajectoryPose * p) {
        walkers.emplace_back(n->Data(), p->Data());
        return true;
      });
    std::sort(walkers.begin(), walkers.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});
    if (walkers.empty() || walkers.front().first != name_) {
      return;
    }
    gz::msgs::Pose_V msg;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    msg.mutable_header()->mutable_stamp()->set_sec(static_cast<int64_t>(ns / 1000000000));
    msg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(ns % 1000000000));
    auto frame = msg.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value(frame_id_);
    for (const auto & [walker, pose] : walkers) {
      auto p = msg.add_pose();
      p->set_name(walker);
      p->mutable_position()->set_x(pose.Pos().X());
      p->mutable_position()->set_y(pose.Pos().Y());
      p->mutable_position()->set_z(0.0);
      p->mutable_orientation()->set_w(pose.Rot().W());
      p->mutable_orientation()->set_x(pose.Rot().X());
      p->mutable_orientation()->set_y(pose.Rot().Y());
      p->mutable_orientation()->set_z(pose.Rot().Z());
    }
    publisher_.Publish(msg);
  }

private:
  // there and back: p0 .. pn .. p0
  void BuildRoute()
  {
    route_ = points_;
    for (int i = static_cast<int>(points_.size()) - 2; i >= 0; --i) {
      route_.push_back(points_[i]);
    }
    cumulative_ = {0.0};
    for (size_t i = 1; i < route_.size(); ++i) {
      cumulative_.push_back(cumulative_.back() + route_[i].Distance(route_[i - 1]));
    }
    length_ = cumulative_.back();
  }

  // pose (z = 0, facing the walking direction) after walking s metres along the route
  Pose3d At(double s) const
  {
    if (route_.size() < 2 || length_ <= 0.0) {
      return Pose3d(points_.front().X(), points_.front().Y(), 0, 0, 0, 0);
    }
    s = std::fmod(s, length_);
    size_t i = std::upper_bound(cumulative_.begin(), cumulative_.end(), s) -
      cumulative_.begin();
    i = std::clamp<size_t>(i, 1, route_.size() - 1);
    const Vector2d & a = route_[i - 1];
    const Vector2d & b = route_[i];
    const double seg = cumulative_[i] - cumulative_[i - 1];
    const double f = seg > 0.0 ? (s - cumulative_[i - 1]) / seg : 0.0;
    const Vector2d p = a + (b - a) * f;
    return Pose3d(p.X(), p.Y(), 0, 0, 0, std::atan2(b.Y() - a.Y(), b.X() - a.X()));
  }

  // the pose turned to the walking direction (the route's direction, or back along it)
  Pose3d Facing(const Pose3d & p) const
  {
    return dir_ > 0.0 ? p : Pose3d(p.Pos(), Quaterniond(0, 0, p.Rot().Yaw() + GZ_PI));
  }

  // collision box of each robot in its model frame, once the robot has been spawned
  void FindRobots(const sim::EntityComponentManager & ecm)
  {
    for (auto & r : robots_) {
      if (r.ready) {
        continue;
      }
      r.entity = ecm.EntityByComponents(components::Name(r.name), components::Model());
      if (r.entity == sim::kNullEntity) {
        continue;
      }
      bool any = false;
      for (auto link : ecm.ChildrenByComponents(r.entity, components::Link())) {
        auto lp = ecm.Component<components::Pose>(link);
        for (auto col : ecm.ChildrenByComponents(link, components::Collision())) {
          auto cp = ecm.Component<components::Pose>(col);
          auto geo = ecm.Component<components::Geometry>(col);
          if (!lp || !cp || !geo) {
            continue;
          }
          Vector3d h;
          const sdf::Geometry & g = geo->Data();
          if (g.Type() == sdf::GeometryType::BOX && g.BoxShape()) {
            h = g.BoxShape()->Size() / 2.0;
          } else if (g.Type() == sdf::GeometryType::CYLINDER && g.CylinderShape()) {
            const double rad = g.CylinderShape()->Radius();
            h = Vector3d(rad, rad, g.CylinderShape()->Length() / 2.0);
          } else if (g.Type() == sdf::GeometryType::SPHERE && g.SphereShape()) {
            const double rad = g.SphereShape()->Radius();
            h = Vector3d(rad, rad, rad);
          } else {
            continue;
          }
          for (int k = 0; k < 8; ++k) {
            const Vector3d corner((k & 1) ? h.X() : -h.X(), (k & 2) ? h.Y() : -h.Y(),
              (k & 4) ? h.Z() : -h.Z());
            const Vector3d in_link = cp->Data().Pos() + cp->Data().Rot().RotateVector(corner);
            const Vector3d in_model =
              lp->Data().Pos() + lp->Data().Rot().RotateVector(in_link);
            if (!any) {
              r.min_x = r.max_x = in_model.X();
              r.min_y = r.max_y = in_model.Y();
              any = true;
            }
            r.min_x = std::min(r.min_x, in_model.X());
            r.max_x = std::max(r.max_x, in_model.X());
            r.min_y = std::min(r.min_y, in_model.Y());
            r.max_y = std::max(r.max_y, in_model.Y());
          }
        }
      }
      if (any) {
        r.ready = true;
        gzmsg << "PedestrianWalker [" << name_ << "]: robot [" << r.name << "] box x "
              << r.min_x << ".." << r.max_x << ", y " << r.min_y << ".." << r.max_y << "\n";
      }
    }
  }

  // distance of a point from a robot's collision box on the ground (0 inside the box)
  static double Gap(const Robot & r, const Pose3d & pose, const Vector3d & p)
  {
    const Vector3d local = pose.Rot().RotateVectorReverse(
      Vector3d(p.X(), p.Y(), 0.0) - Vector3d(pose.Pos().X(), pose.Pos().Y(), 0.0));
    const double dx = std::max({r.min_x - local.X(), 0.0, local.X() - r.max_x});
    const double dy = std::max({r.min_y - local.Y(), 0.0, local.Y() - r.max_y});
    return std::hypot(dx, dy);
  }

  bool MayStep(
    const Vector3d & now, const Vector3d & next, const Vector2d & ahead,
    const sim::EntityComponentManager & ecm) const
  {
    for (const auto & r : robots_) {
      if (!r.ready) {
        continue;
      }
      auto rp = ecm.Component<components::Pose>(r.entity);
      if (!rp) {
        continue;
      }
      const Pose3d & pose = rp->Data();
      if (attentive_ &&
        Vector2d(pose.Pos().X(), pose.Pos().Y()).Distance(ahead) < stop_distance_)
      {
        return false;
      }
      const double gap = Gap(r, pose, next);
      const double gap_now = Gap(r, pose, now);
      const Vector2d centre(pose.Pos().X(), pose.Pos().Y());
      const bool away = gap > gap_now || (gap_now <= 0.0 &&
        centre.Distance(Vector2d(next.X(), next.Y())) >
        centre.Distance(Vector2d(now.X(), now.Y())));
      if (gap < radius_ && !away) {
        return false;               // would step into the robot's body (not away from it)
      }
    }
    return true;
  }

  sim::Entity actor_{sim::kNullEntity};
  std::string name_;
  std::vector<Vector2d> points_, route_;
  std::vector<double> cumulative_;
  double length_{0.0}, s_{0.0};
  double speed_{1.0}, radius_{0.25}, stop_distance_{1.2}, look_ahead_{0.8};
  double max_wait_{8.0}, waited_{0.0}, dir_{1.0};
  double anim_per_metre_{4.58837}, period_{0.1};
  bool attentive_{true}, ok_{false}, started_{false};
  std::string frame_id_{"map"};
  std::vector<Robot> robots_;
  std::chrono::steady_clock::duration last_update_{0}, last_publish_{0};
  gz::transport::Node node_;
  gz::transport::Node::Publisher publisher_;
};

}  // namespace campus_delivery_gazebo

GZ_ADD_PLUGIN(
  campus_delivery_gazebo::PedestrianWalker, gz::sim::System,
  campus_delivery_gazebo::PedestrianWalker::ISystemConfigure,
  campus_delivery_gazebo::PedestrianWalker::ISystemPreUpdate,
  campus_delivery_gazebo::PedestrianWalker::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
  campus_delivery_gazebo::PedestrianWalker, "campus_delivery_gazebo::PedestrianWalker")
