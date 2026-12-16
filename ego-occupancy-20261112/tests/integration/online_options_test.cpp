#include <ego_occupancy/options.h>

#include <iostream>
#include <stdexcept>
int main() {
  try {
    auto options = ego_occupancy::parseOptions({"--live", "--lock-root", "/tmp", "--vocabulary",
                                                "v", "--camera", "c", "--map-config", "m",
                                                "--output", "o", "--planning-config", "p",
                                                "--probe-start-m", "0.5", "--probe-goal-m", "0.9"});
    if (options.planning_config != "p" || options.probe_start_m != .5 || options.probe_goal_m != .9)
      throw std::runtime_error("planning options missing");
    bool rejected = false;
    try {
      ego_occupancy::parseOptions({"--live", "--lock-root", "/tmp", "--vocabulary", "v", "--camera",
                                   "c", "--map-config", "m", "--output", "o", "--planning-config",
                                   "p", "--probe-start-m", "1", "--probe-goal-m", "0.4"});
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    if (!rejected) throw std::runtime_error("invalid probe accepted");
    std::vector<std::string> measured{"--dataset", "frames", "--vocabulary", "v", "--camera", "c",
                                      "--map-config", "m", "--output", "o", "--planning-config", "p",
                                      "--plan-start", "odometry"};
    rejected = false;
    try {
      ego_occupancy::parseOptions(measured);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    if (!rejected) throw std::runtime_error("odometry trigger accepted without odometry config");
    measured.insert(measured.end(), {"--odometry-config", "odom.yaml", "--probe-goal-m", "0.4"});
    options = ego_occupancy::parseOptions(measured);
    if (!options.odometry_start || options.odometry_config != "odom.yaml")
      throw std::runtime_error("odometry options missing");
    const std::vector<std::string> mission{"--dataset", "frames", "--vocabulary", "v", "--camera",
                                          "c", "--map-config", "m", "--output", "o", "--no-viewer",
                                          "--mission-config", "mission.yaml", "--planning-config",
                                          "p", "--odometry-config", "odom.yaml"};
    if (ego_occupancy::parseOptions(mission).viewer ||
        ego_occupancy::usage().find("--mission-config") == std::string::npos)
      throw std::runtime_error("headless mission option missing");
    if (ego_occupancy::parseOptions(mission).hand)
      throw std::runtime_error("default mission must remain automatic");
    auto hand_mission = mission;
    hand_mission.push_back("--hand");
    // Must accept a valueless flag; both argument orders must work.
    if (!ego_occupancy::parseOptions(hand_mission).hand)
      throw std::runtime_error("hand mode missing");
    hand_mission.insert(hand_mission.begin(), "--hand");
    if (!ego_occupancy::parseOptions(hand_mission).hand)
      throw std::runtime_error("hand mode missing");
    auto missing_odometry = mission;
    missing_odometry.resize(missing_odometry.size() - 2);
    rejected = false;
    try {
      ego_occupancy::parseOptions(missing_odometry);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    if (!rejected) throw std::runtime_error("mission accepted without ORB odometry config");
    std::cout << "PASS online options\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
