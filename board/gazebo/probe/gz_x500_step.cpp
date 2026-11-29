#include <gz/msgs/actuators.pb.h>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

#include <unistd.h>

namespace
{
struct Snapshot
{
  double simTimeS{0.0};
  std::array<double, 3> position{};
  std::array<double, 4> orientation{};
  std::array<double, 3> linearVelocity{};
  std::array<double, 3> angularVelocity{};
  std::array<double, 3> linearAcceleration{};
  std::array<double, 3> angularAcceleration{};
  bool ready{false};
};

class X500ProbeSystem final : public gz::sim::System,
                              public gz::sim::ISystemConfigure,
                              public gz::sim::ISystemConfigurePriority,
                              public gz::sim::ISystemPreUpdate,
                              public gz::sim::ISystemPostUpdate
{
  public: explicit X500ProbeSystem(double _rotorSpeed)
      : rotorSpeed(_rotorSpeed)
  {
  }

  public: gz::sim::System::PriorityType ConfigurePriority() override
  {
    return gz::sim::systems::kPrePhysicsPriority;
  }

  public: void Configure(const gz::sim::Entity &,
                         const std::shared_ptr<const sdf::Element> &,
                         gz::sim::EntityComponentManager &_ecm,
                         gz::sim::EventManager &) override
  {
    this->modelEntity = _ecm.EntityByComponents(
        gz::sim::components::Model(), gz::sim::components::Name("x500"));
    if (this->modelEntity == gz::sim::kNullEntity)
    {
      this->error = "x500 model entity was not found";
      return;
    }

    const gz::sim::Model model(this->modelEntity);
    this->linkEntity = model.LinkByName(_ecm, "base_link");
    if (this->linkEntity == gz::sim::kNullEntity)
    {
      this->error = "x500 base_link entity was not found";
      return;
    }

    const gz::sim::Link link(this->linkEntity);
    link.EnableVelocityChecks(_ecm);
    link.EnableAccelerationChecks(_ecm);
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &,
                         gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->error.empty())
      return;

    gz::msgs::Actuators command;
    for (int i = 0; i < 4; ++i)
      command.add_velocity(this->rotorSpeed);

    auto *component =
        _ecm.Component<gz::sim::components::Actuators>(this->modelEntity);
    if (component == nullptr)
    {
      component = _ecm.CreateComponent(
          this->modelEntity, gz::sim::components::Actuators(command));
      if (component == nullptr)
        this->error = "failed to create the x500 Actuators component";
      return;
    }

    _ecm.SetComponentData<gz::sim::components::Actuators>(
        this->modelEntity, command);
  }

  public: void PostUpdate(const gz::sim::UpdateInfo &_info,
                          const gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->error.empty())
      return;

    const gz::sim::Link link(this->linkEntity);
    const auto pose = link.WorldPose(_ecm);
    const auto linearVelocity = link.WorldLinearVelocity(_ecm);
    const auto angularVelocity = link.WorldAngularVelocity(_ecm);
    const auto linearAcceleration = link.WorldLinearAcceleration(_ecm);
    const auto angularAcceleration = link.WorldAngularAcceleration(_ecm);
    if (!pose || !linearVelocity || !angularVelocity ||
        !linearAcceleration || !angularAcceleration)
    {
      this->error = "one or more base_link world state values are unavailable";
      return;
    }

    Snapshot next;
    next.simTimeS = std::chrono::duration<double>(_info.simTime).count();
    next.position = {pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z()};
    next.orientation = {pose->Rot().W(), pose->Rot().X(), pose->Rot().Y(),
                        pose->Rot().Z()};
    next.linearVelocity = {linearVelocity->X(), linearVelocity->Y(),
                           linearVelocity->Z()};
    next.angularVelocity = {angularVelocity->X(), angularVelocity->Y(),
                            angularVelocity->Z()};
    next.linearAcceleration = {linearAcceleration->X(),
                               linearAcceleration->Y(),
                               linearAcceleration->Z()};
    next.angularAcceleration = {angularAcceleration->X(),
                                angularAcceleration->Y(),
                                angularAcceleration->Z()};
    next.ready = true;
    this->snapshot = next;
  }

  public: const Snapshot &State() const
  {
    return this->snapshot;
  }

  public: const std::string &Error() const
  {
    return this->error;
  }

  private: double rotorSpeed;
  private: gz::sim::Entity modelEntity{gz::sim::kNullEntity};
  private: gz::sim::Entity linkEntity{gz::sim::kNullEntity};
  private: Snapshot snapshot;
  private: std::string error;
};

double ParseDouble(const char *_text, const char *_name)
{
  errno = 0;
  char *end = nullptr;
  const double value = std::strtod(_text, &end);
  if (errno != 0 || end == _text || *end != '\0' || !std::isfinite(value))
    throw std::invalid_argument(std::string("invalid ") + _name + ": " + _text);
  return value;
}

unsigned long long ParseUnsigned(const char *_text, const char *_name)
{
  if (_text[0] == '\0' || _text[0] == '-')
    throw std::invalid_argument(std::string("invalid ") + _name + ": " + _text);

  errno = 0;
  char *end = nullptr;
  const unsigned long long value = std::strtoull(_text, &end, 10);
  if (errno != 0 || end == _text || *end != '\0')
    throw std::invalid_argument(std::string("invalid ") + _name + ": " + _text);
  return value;
}

std::string MakeWorld(double _stepSize)
{
  std::ostringstream sdf;
  sdf << std::setprecision(17)
      << "<?xml version='1.0'?>\n"
      << "<sdf version='1.9'>\n"
      << "  <world name='x500_step_world'>\n"
      << "    <gravity>0 0 -9.8</gravity>\n"
      << "    <physics name='step_physics' type='ignored'>\n"
      << "      <max_step_size>" << _stepSize << "</max_step_size>\n"
      << "      <real_time_factor>0</real_time_factor>\n"
      << "    </physics>\n"
      << "    <plugin filename='gz-sim-physics-system' "
      << "name='gz::sim::systems::Physics'/>\n"
      << "    <model name='ground_plane'>\n"
      << "      <static>true</static>\n"
      << "      <link name='link'>\n"
      << "        <collision name='collision'>\n"
      << "          <geometry><plane><normal>0 0 1</normal>"
      << "<size>100 100</size></plane></geometry>\n"
      << "        </collision>\n"
      << "        <visual name='visual'>\n"
      << "          <geometry><plane><normal>0 0 1</normal>"
      << "<size>100 100</size></plane></geometry>\n"
      << "        </visual>\n"
      << "      </link>\n"
      << "    </model>\n"
      << "    <include>\n"
      << "      <uri>model://x500</uri>\n"
      << "      <pose>0 0 1 0 0 0</pose>\n"
      << "    </include>\n"
      << "  </world>\n"
      << "</sdf>\n";
  return sdf.str();
}

void SetPrivateTransportEnvironment()
{
  if (setenv("GZ_IP", "127.0.0.1", 1) != 0)
    throw std::runtime_error(std::string("setenv GZ_IP failed: ") +
                             std::strerror(errno));

  const auto tick = std::chrono::steady_clock::now().time_since_epoch().count();
  const std::string partition = "gz_x500_step_" +
      std::to_string(static_cast<long long>(getpid())) + "_" +
      std::to_string(tick);
  if (setenv("GZ_PARTITION", partition.c_str(), 1) != 0)
    throw std::runtime_error(std::string("setenv GZ_PARTITION failed: ") +
                             std::strerror(errno));
}

void WriteRow(std::FILE *_file, unsigned long long _step,
              const Snapshot &_state)
{
  std::fprintf(
      _file,
      "%llu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,"
      "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
      _step, _state.simTimeS,
      _state.position[0], _state.position[1], _state.position[2],
      _state.orientation[0], _state.orientation[1], _state.orientation[2],
      _state.orientation[3], _state.linearVelocity[0],
      _state.linearVelocity[1], _state.linearVelocity[2],
      _state.angularVelocity[0], _state.angularVelocity[1],
      _state.angularVelocity[2], _state.linearAcceleration[0],
      _state.linearAcceleration[1], _state.linearAcceleration[2]);
}
}  // namespace

int main(int argc, char **argv)
{
  if (argc < 4 || argc > 6)
  {
    std::fprintf(stderr,
        "usage: %s <out.csv> <rotor_rad_s> <steps> [step_s] [seed]\n",
        argv[0]);
    return 2;
  }

  try
  {
    const double rotorSpeed = ParseDouble(argv[2], "rotor_rad_s");
    const unsigned long long steps = ParseUnsigned(argv[3], "steps");
    const double stepSize = argc >= 5 ? ParseDouble(argv[4], "step_s") : 0.0005;
    const unsigned long long seedValue =
        argc >= 6 ? ParseUnsigned(argv[5], "seed") : 1;
    if (rotorSpeed < 0.0)
      throw std::invalid_argument("rotor_rad_s must be nonnegative");
    if (steps == 0)
      throw std::invalid_argument("steps must be greater than zero");
    if (stepSize <= 0.0)
      throw std::invalid_argument("step_s must be greater than zero");
    if (seedValue > std::numeric_limits<unsigned int>::max())
      throw std::invalid_argument("seed is out of range");

    SetPrivateTransportEnvironment();

    gz::sim::ServerConfig config;
    if (!config.SetSdfString(MakeWorld(stepSize)))
      throw std::runtime_error("ServerConfig rejected the world SDF");
    config.SetSeed(static_cast<unsigned int>(seedValue));

    gz::sim::Server server(config);
    auto system = std::make_shared<X500ProbeSystem>(rotorSpeed);
    const auto added = server.AddSystem(system);
    if (!added || !*added)
      throw std::runtime_error("Server::AddSystem failed");

    std::FILE *output = std::fopen(argv[1], "w");
    if (output == nullptr)
      throw std::runtime_error(std::string("failed to open output CSV: ") +
                               std::strerror(errno));
    std::unique_ptr<std::FILE, decltype(&std::fclose)> file(output, &std::fclose);
    std::fprintf(file.get(),
        "step,sim_time_s,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az\n");

    const auto start = std::chrono::steady_clock::now();
    for (unsigned long long step = 1; step <= steps; ++step)
    {
      if (!server.RunOnce(false))
        throw std::runtime_error("Server::RunOnce(false) failed at step " +
                                 std::to_string(step));
      if (!system->Error().empty())
        throw std::runtime_error(system->Error());
      if (!system->State().ready)
        throw std::runtime_error("no PostUpdate state at step " +
                                 std::to_string(step));
      WriteRow(file.get(), step, system->State());
    }
    if (std::fflush(file.get()) != 0)
      throw std::runtime_error(std::string("failed to flush output CSV: ") +
                               std::strerror(errno));
    const auto end = std::chrono::steady_clock::now();

    const double wallSeconds = std::chrono::duration<double>(end - start).count();
    const double microsecondsPerStep = wallSeconds * 1e6 / steps;
    std::printf("total_wall_s=%.17g\nwall_us_per_step=%.17g\n",
                wallSeconds, microsecondsPerStep);
    return 0;
  }
  catch (const std::exception &error)
  {
    std::fprintf(stderr, "gz_x500_step: %s\n", error.what());
    return 1;
  }
}
