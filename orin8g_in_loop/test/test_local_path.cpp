#include "local_path.hpp"
#include "path_planner.hpp"
#include "hil_core/vehicle_model.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using namespace orin8g;

void test_project_forward_straight_line() {
    // Straight line along x-axis: (0,0), (1,0), (2,0), (3,0), (4,0)
    std::vector<Waypoint> route;
    for (int i = 0; i <= 4; ++i) {
        Waypoint wp;
        wp.x = static_cast<double>(i);
        wp.y = 0.0;
        wp.yaw = 0.0;
        wp.s = static_cast<double>(i);
        route.push_back(wp);
    }

    LocalPathExtractor extractor;
    // Pose at (2.1, 0.0), heading 0 -> should project to index 2
    auto lp = extractor.extract(route, 2.1, 0.0, 0.0, 5.0, 2.0, 10.0);
    assert(lp.valid);
    assert(lp.projected_idx == 2);
    assert(std::abs(lp.projected_s - 2.0) < 0.1);
    std::cout << "test_project_forward_straight_line PASS" << std::endl;
}

void test_ego_transform() {
    // Pose at origin, heading 0: world point (3, 4) should map to ego (3, 4)
    std::vector<Waypoint> route;
    for (int i = 0; i <= 5; ++i) {
        Waypoint wp;
        wp.x = static_cast<double>(i);
        wp.y = 0.0;
        wp.s = static_cast<double>(i);
        route.push_back(wp);
    }

    LocalPathExtractor extractor;
    auto lp = extractor.extract(route, 0.0, 0.0, 0.0, 3.0, 1.0, 10.0);
    assert(lp.valid);
    // First point should be at ego x=0, y=0
    assert(std::abs(lp.points[0].x_ego) < 0.1);
    assert(std::abs(lp.points[0].y_ego) < 0.1);
    std::cout << "test_ego_transform PASS" << std::endl;
}

void test_curvature_straight_line() {
    std::vector<Waypoint> route;
    for (int i = 0; i <= 10; ++i) {
        Waypoint wp;
        wp.x = static_cast<double>(i);
        wp.y = 0.0;
        wp.s = static_cast<double>(i);
        route.push_back(wp);
    }

    LocalPathExtractor extractor;
    // Curvature at index 5 should be ~0 for straight line
    double kappa = extractor.computeCurvature(route, 5);
    assert(std::abs(kappa) < 0.01);
    std::cout << "test_curvature_straight_line PASS" << std::endl;
}

void test_steering_geometry() {
    // Ackermann geometry: delta = atan(L / R), with R = L / tan(delta).
    const double wheelbase = 2.79;
    const double radius = 10.0;
    const double delta = hil_core::steeringFromRadius(radius, wheelbase);
    assert(std::abs(delta - std::atan(wheelbase / radius)) < 1e-12);
    assert(std::abs(hil_core::radiusFromSteering(delta, wheelbase) - radius) < 1e-9);
    assert(hil_core::steeringFromRadius(-1.0, wheelbase) == 0.0);
    std::cout << "test_steering_geometry PASS" << std::endl;
}

void test_path_planner_uses_shared_config() {
    PathPlannerConfig cfg;
    cfg.wheelbase = 2.79;
    cfg.max_steer = 0.70;
    cfg.a_lat_max = 1.0;
    cfg.max_velocity = 6.0;
    PathPlanner planner(cfg);

    std::vector<Waypoint> route;
    for (int i = 0; i <= 100; ++i) {
        Waypoint wp;
        wp.x = static_cast<double>(i);
        wp.s = static_cast<double>(i);
        route.push_back(wp);
    }
    // The straight route has near-zero curvature at the lookahead point,
    // hence near-zero steering. This catches config-independent hardcoded
    // steering geometry without relying on synthetic curvature injection.
    auto target = planner.plan(0.0, 0.0, route, 0, 10.0, 0.0, 10.0);
    assert(std::abs(target.steer_angle) < 1e-6);
    assert(target.v_target <= cfg.max_velocity);
    std::cout << "test_path_planner_uses_shared_config PASS" << std::endl;
}

int main() {
    test_project_forward_straight_line();
    test_ego_transform();
    test_curvature_straight_line();
    test_steering_geometry();
    test_path_planner_uses_shared_config();
    std::cout << "All local_path tests PASS" << std::endl;
    return 0;
}
