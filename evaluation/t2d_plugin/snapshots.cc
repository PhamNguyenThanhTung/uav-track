#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/plugin/Register.hh>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <vector>
#include <string>
#include <map>
#include <algorithm>

class Snapshots : public gz::sim::System, public gz::sim::ISystemPostUpdate
{
  std::ofstream output;
  std::size_t next = 0;
  std::vector<double> planned{0, 39, 40, 42, 50, 62, 66, 82, 102, 162, 188, 236};
  double last_continuous = -1.0;
  double continuous_max_s = 40.0;
  bool env_initialized = false;

  struct EntityHist {
    double time = -1.0;
    gz::math::Vector3d pos;
    gz::math::Quaterniond rot;
  };
  std::map<std::string, EntityHist> history;

public:
  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused) return;
    if (!env_initialized) {
      env_initialized = true;
      if (const char * max_s_env = std::getenv("T2D_CONTINUOUS_MAX_S")) {
        if (max_s_env[0] != '\0') {
          std::string normalized(max_s_env);
          std::replace(normalized.begin(), normalized.end(), ',', '.');
          char * endptr = nullptr;
          double parsed = std::strtod(normalized.c_str(), &endptr);
          if (endptr != normalized.c_str() && *endptr == '\0' && std::isfinite(parsed) && parsed >= 0.0) {
            continuous_max_s = parsed;
          }
        }
      }
    }
    double time = std::chrono::duration<double>(info.simTime).count();

    bool is_planned = false;
    double current_planned = -1.0;
    if (next < planned.size() && time + 1e-9 >= planned[next]) {
      is_planned = true;
      current_planned = planned[next++];
    }

    bool is_continuous = (time <= continuous_max_s + 1e-9 && (last_continuous < 0 || time - last_continuous >= 0.05 - 1e-9));
    if (is_continuous) {
      last_continuous = time;
    }

    if (!is_planned && !is_continuous) return;

    if (!output.is_open())
    {
      const char * directory = std::getenv("SNAPSHOTS_OUT");
      if (!directory || directory[0] == '\0') {
        directory = std::getenv("T2D_OUT");
      }
      if (!directory || directory[0] == '\0') return;
      output.open(std::string(directory) + "/world_snapshots.jsonl");
      if (!output.is_open()) return;
    }
    output.precision(17);
    output << "{\"planned\":";
    if (is_planned) {
      output << current_planned;
    } else {
      output << "null";
    }
    const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    output << ",\"continuous\":" << (is_continuous ? "true" : "false")
           << ",\"actual\":" << time << ",\"wall_ns\":" << wall_ns << ",\"entities\":{";

    bool first = true;
    ecm.Each<gz::sim::components::Name>(
      [&](const gz::sim::Entity &id, const gz::sim::components::Name *name)
      {
        auto n = name->Data();
        if (n != "person_a" && n != "person_b" && n != "person_c" &&
            n != "custom_x500_gimbal_down" && n != "camera_link" && n != "gimbal_yaw_link")
          return true;
        auto pose = gz::sim::worldPose(id, ecm);
        auto world = ecm.Component<gz::sim::components::WorldPose>(id);
        auto trajectory = ecm.Component<gz::sim::components::TrajectoryPose>(id);
        if (world) pose = world->Data();
        else if (trajectory) pose = pose * trajectory->Data();

        gz::math::Vector3d lin_vel(0, 0, 0);
        gz::math::Vector3d ang_vel(0, 0, 0);
        auto h_it = history.find(n);
        if (h_it != history.end() && time > h_it->second.time + 1e-6) {
          double dt = time - h_it->second.time;
          lin_vel = (pose.Pos() - h_it->second.pos) / dt;
          auto q_rel = pose.Rot() * h_it->second.rot.Inverse();
          ang_vel = q_rel.Euler() / dt;
        }
        history[n] = {time, pose.Pos(), pose.Rot()};

        if (!first) output << ",";
        first = false;
        output << "\"" << n << "\":{\"position\":[" << pose.Pos().X() << "," << pose.Pos().Y() << "," << pose.Pos().Z()
               << "],\"quaternion_wxyz\":[" << pose.Rot().W() << "," << pose.Rot().X() << ","
               << pose.Rot().Y() << "," << pose.Rot().Z() << "],\"linear_velocity\":["
               << lin_vel.X() << "," << lin_vel.Y() << "," << lin_vel.Z() << "],\"angular_velocity\":["
               << ang_vel.X() << "," << ang_vel.Y() << "," << ang_vel.Z() << "],\"trajectory_component\":"
               << (trajectory ? "true" : "false") << ",\"world_pose_component\":"
               << (world ? "true" : "false") << "}";
        return true;
      });
    output << "}}\n";
    output.flush();
  }
};
GZ_ADD_PLUGIN(Snapshots, gz::sim::System, gz::sim::ISystemPostUpdate)
