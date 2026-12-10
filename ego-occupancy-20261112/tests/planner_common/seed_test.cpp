#include <ego_planner/seed_builder.h>
#include <cmath>
#include "test_support.h"
using namespace ego_planner;
using namespace planning_test;
int main() {
  try {
    PlanningConfig config;
    PlanningRequest request;
    request.goal.position = {4, 0, 0};
    auto seed = SeedBuilder{}.build(request, config);
    CHECK(std::abs(seed.reference.duration() - 4.5) < 1e-9);
    CHECK(std::abs(seed.interval - .12) < 1e-9);
    std::vector<Vec3> samples;
    for (double t = 0; t < seed.reference.duration(); t += seed.interval)
      samples.push_back(seed.reference.evaluate(t));
    const auto native = Bspline::Parameterize(samples, seed.boundary, seed.interval);
    CHECK((seed.spline.controlPoints() - native.controlPoints()).norm() < 1e-10);
    config.max_velocity = 1.5;
    const auto faster = SeedBuilder{}.build(request, config);
    CHECK(std::abs(faster.reference.duration() - (4. / 1.5 + .75)) < 1e-9);
    CHECK(std::abs(faster.interval - .08) < 1e-9);
    CHECK(faster.spline.duration() < seed.spline.duration());
    request.goal.position = {.3, 0, 0};
    const auto short_seed = SeedBuilder{}.build(request, config);
    CHECK(std::abs(short_seed.reference.duration() - std::sqrt(.3 / 2)) < 1e-9);
    Reject([&] { auto bad=config; bad.max_velocity=0; SeedBuilder{}.build(request,bad); });
    Reject([&] { auto bad=config; bad.control_point_spacing=1e-300;
                 SeedBuilder{}.build(request,bad); });
    std::cout << "PASS native polynomial time, ts, least-squares seed and resource guards\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
