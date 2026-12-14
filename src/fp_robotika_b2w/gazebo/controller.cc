#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <limits>
#include <stdexcept>
#include <vector>
#include <sdf/Box.hh>

#include <gz/common/Console.hh>
#include <gz/msgs/cameratrack.pb.h>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace {
constexpr std::size_t jointCount = 16;
constexpr std::size_t rayCount = 121;
constexpr double rayRange = 8.0;
constexpr double halfScan = 1.5707963267948966;
constexpr char modelName[] = "b2w_piper";
namespace components = gz::sim::components;

struct Actuator {
  const char *name;
  double rest;
  double scale;
  double stiffness;
  double damping;
  double effortLimit;
  double lower;
  double upper;
};

struct State {
  double time;
  double position[3];
  double yaw;
  double angularVelocity[3];
  double gravity[3];
  double forwardVelocity;
  double jointPosition[jointCount];
  double jointVelocity[jointCount];
  double ranges[rayCount];
  bool scanReady;
  bool obstacleContact;
};

struct WarehouseGate {
  gz::sim::Joint slide;
  double openTime;
  double travel;
};

struct Obstacle {
  gz::sim::Entity collision;
  gz::math::Vector3d halfSize;
};

// Slab intersection in the collision box frame. The hallway scan is level.
double RayBox(const gz::math::Vector3d &origin, const gz::math::Vector3d &direction,
              const gz::math::Vector3d &halfSize, double maxRange) {
  double near = 0.0;
  double far = maxRange;
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(direction[axis]) < 1e-9) {
      if (std::abs(origin[axis]) > halfSize[axis])
        return maxRange;
      continue;
    }
    const double a = (-halfSize[axis] - origin[axis]) / direction[axis];
    const double b = (halfSize[axis] - origin[axis]) / direction[axis];
    near = std::max(near, std::min(a, b));
    far = std::min(far, std::max(a, b));
    if (near > far)
      return maxRange;
  }
  return near;
}

using Infer = int (*)(const State *, double *);

class Controller : public gz::sim::System,
                   public gz::sim::ISystemConfigure,
                   public gz::sim::ISystemPreUpdate,
                   public gz::sim::ISystemReset {
 public:
  Controller(gz::sim::Server &server, const Actuator *actuators,
             unsigned int decimation, bool showGui, bool scanEnabled, Infer infer)
      : server(server), decimation(decimation), infer(infer), scanEnabled(scanEnabled) {
    std::copy_n(actuators, jointCount, this->actuators.begin());
    if (showGui)
      camera = transport.Advertise<gz::msgs::CameraTrack>("/gui/track");
  }

  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    const gz::sim::World world(entity);
    const gz::sim::Model model(world.ModelByName(ecm, modelName));
    base = gz::sim::Link(model.LinkByName(ecm, "base_link"));
    if (!base.Valid(ecm)) {
      Fail("Gazebo could not find the B2W base link");
      return;
    }
    base.EnableVelocityChecks(ecm);
    if (scanEnabled) {
      ecm.Each<components::Collision, components::Name, components::Geometry>(
          [&](const gz::sim::Entity &id, const components::Collision *,
              const components::Name *name, const components::Geometry *geometry) {
            if (name->Data() == "mission_obstacle" && geometry->Data().BoxShape())
              obstacles.push_back({id, geometry->Data().BoxShape()->Size() * 0.5});
            return true;
          });
      for (const auto &obstacle : obstacles)
        ecm.CreateComponent(obstacle.collision, components::ContactSensorData());
      // Gate motion depends on simulation time, independently of the ROS robot.
      AddGate(world, ecm, "gate_a", 8.0, 2.0);
      AddGate(world, ecm, "gate_b", 29.0, -2.0);
    }
    for (std::size_t i = 0; i < jointCount; ++i) {
      joints[i] = gz::sim::Joint(model.JointByName(ecm, actuators[i].name));
      if (!joints[i].Valid(ecm)) {
        Fail(actuators[i].name);
        return;
      }
      joints[i].EnablePositionCheck(ecm);
      joints[i].EnableVelocityCheck(ecm);
    }
  }

  void Reset(const gz::sim::UpdateInfo &,
             gz::sim::EntityComponentManager &) override {
    steps = 0;
    reset = true;
    action.fill(0);
    state.obstacleContact = false;
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (failed) {
      server.Stop();
      return;
    }
    if (info.paused)
      return;
    const double time = std::chrono::duration<double>(info.simTime - info.dt).count();
    for (auto &gate : gates) {
      const auto position = gate.slide.Position(ecm);
      if (position && !position->empty()) {
        const double target = time >= gate.openTime ? gate.travel : 0.0;
        gate.slide.SetVelocity(ecm, {std::clamp(3.0 * (target - position->front()), -0.9, 0.9)});
      }
    }
    if (!state.obstacleContact) {
      for (const auto &obstacle : obstacles) {
        const auto *contacts = ecm.Component<components::ContactSensorData>(obstacle.collision);
        if (contacts && contacts->Data().contact_size() > 0)
          state.obstacleContact = true;
      }
    }
    if (reset) {
      for (std::size_t i = 0; i < jointCount; ++i) {
        joints[i].ResetPosition(ecm, {actuators[i].rest});
        joints[i].ResetVelocity(ecm, {0.0});
      }
      reset = false;
      return;
    }

    for (std::size_t i = 0; i < jointCount; ++i) {
      const auto position = joints[i].Position(ecm);
      const auto velocity = joints[i].Velocity(ecm);
      if (!position || position->empty() || !velocity || velocity->empty()) {
        Fail("Gazebo did not report joint position and velocity");
        return;
      }
      state.jointPosition[i] = position->front();
      state.jointVelocity[i] = velocity->front();
    }

    if (steps++ % decimation == 0) {
      const auto pose = base.WorldPose(ecm);
      const auto angular = base.WorldAngularVelocity(ecm);
      const auto linear = base.WorldLinearVelocity(ecm);
      if (!pose || !angular || !linear) {
        Fail("Gazebo did not report the B2W base state");
        return;
      }
      state.time = time;
      if (scanEnabled)
        ReadScan(*pose, ecm);
      if (camera && !cameraSet && state.time >= 2.0 && camera.HasConnections()) {
        gz::msgs::CameraTrack track;
        track.set_track_mode(gz::msgs::CameraTrack::FOLLOW);
        track.mutable_follow_target()->set_name(modelName);
        auto *offset = track.mutable_follow_offset();
        offset->set_x(-2.7);
        offset->set_y(2.4);
        offset->set_z(1.5);
        track.set_follow_pgain(0.1);
        track.set_track_pgain(0.1);
        cameraSet = camera.Publish(track);
      }
      state.yaw = pose->Rot().Yaw();
      const auto bodyAngular = pose->Rot().RotateVectorReverse(*angular);
      const auto gravity = pose->Rot().RotateVectorReverse({0.0, 0.0, -1.0});
      state.forwardVelocity = pose->Rot().RotateVectorReverse(*linear).X();
      for (int axis = 0; axis < 3; ++axis) {
        state.position[axis] = pose->Pos()[axis];
        state.angularVelocity[axis] = bodyAngular[axis];
        state.gravity[axis] = gravity[axis];
      }
      const int result = infer(&state, action.data());
      if (result != 0) {
        failed = result < 0;
        server.Stop();
        return;
      }
    }

    for (std::size_t i = 0; i < jointCount; ++i) {
      const auto &motor = actuators[i];
      const double demand = action[i] * motor.scale;
      const double velocity = state.jointVelocity[i];
      double effort = motor.damping * (demand - velocity);
      if (motor.stiffness > 0.0) {
        const double position = state.jointPosition[i];
        const double target = std::clamp(motor.rest + demand, motor.lower, motor.upper);
        effort = motor.stiffness * (target - position) - motor.damping * velocity;
      }
      joints[i].SetForce(ecm, {std::clamp(effort, -motor.effortLimit, motor.effortLimit)});
    }
  }

  bool failed = false;

 private:
  void ReadScan(const gz::math::Pose3d &basePose, const gz::sim::EntityComponentManager &ecm) {
    const auto origin = basePose.Pos() + gz::math::Vector3d(0, 0, 0.34);
    std::fill_n(state.ranges, rayCount, rayRange);
    for (const auto &obstacle : obstacles) {
      const auto pose = gz::sim::worldPose(obstacle.collision, ecm);
      const auto localOrigin = pose.Rot().RotateVectorReverse(origin - pose.Pos());
      for (std::size_t index = 0; index < rayCount; ++index) {
        const auto angle = basePose.Rot().Yaw() - halfScan + 2.0 * halfScan * index / (rayCount - 1);
        const auto direction = pose.Rot().RotateVectorReverse({std::cos(angle), std::sin(angle), 0});
        state.ranges[index] = RayBox(localOrigin, direction, obstacle.halfSize, state.ranges[index]);
      }
    }
    for (double &range : state.ranges)
      if (range == rayRange)
        range = std::numeric_limits<double>::infinity();
    state.scanReady = !obstacles.empty();
  }

  void AddGate(const gz::sim::World &world, gz::sim::EntityComponentManager &ecm,
               const char *name, double openTime, double travel) {
    const gz::sim::Model model(world.ModelByName(ecm, name));
    gz::sim::Joint joint(model.JointByName(ecm, "slide"));
    if (joint.Valid(ecm)) {
      joint.EnablePositionCheck(ecm);
      gates.push_back({std::move(joint), openTime, travel});
    }
  }

  void Fail(const char *message) {
    std::cerr << "B2W controller: " << message << '\n';
    failed = true;
  }

  gz::sim::Server &server;
  unsigned int decimation;
  Infer infer;
  gz::transport::Node transport;
  gz::transport::Node::Publisher camera;
  gz::sim::Link base{gz::sim::kNullEntity};
  std::vector<Obstacle> obstacles;
  std::vector<WarehouseGate> gates;
  std::array<gz::sim::Joint, jointCount> joints;
  std::array<Actuator, jointCount> actuators{};
  std::array<double, jointCount> action{};
  State state{};
  unsigned int steps = 0;
  bool reset = true;
  bool cameraSet = false;
  bool scanEnabled;
};
}  // namespace

extern "C" int run_b2w(const char *worldFile, const Actuator *actuators,
                       unsigned int decimation, std::uint64_t iterations, bool showGui, bool scanEnabled,
                       Infer infer) {
  try {
    gz::common::Console::SetVerbosity(2);
    gz::sim::ServerConfig config;
    if (!config.SetSdfFile(worldFile))
      throw std::runtime_error("Gazebo could not open the generated world");
    gz::sim::Server server(config);
    auto controller = std::make_shared<Controller>(server, actuators, decimation, showGui, scanEnabled, infer);
    return !server.AddSystem(controller).value_or(false) ||
           !server.Run(true, iterations, false) || controller->failed;
  } catch (const std::exception &error) {
    std::cerr << "Gazebo server: " << error.what() << '\n';
    return 1;
  }
}
