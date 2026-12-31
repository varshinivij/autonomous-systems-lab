#include "pure_pursuit.h"
#include <cmath>
#include <algorithm>

PurePursuitController::PurePursuitController(double target_speed, double lookahead_dist)
    : target_speed_(target_speed), lookahead_dist_(lookahead_dist) {}

ControlOutput PurePursuitController::compute(const VehicleState& state, const Track& track) {
    // Find the lookahead point on the track
    // Start from closest waypoint and walk forward until we exceed lookahead distance
    int closest = track.closest_waypoint(state.pos);
    Vec2 goal = track.waypoint(closest);

    for (int i = 0; i < track.size(); ++i) {
        int idx = (closest + i) % track.size();
        Vec2 wp = track.waypoint(idx);
        double dist = (wp - state.pos).norm();
        if (dist >= lookahead_dist_) {
            goal = wp;
            break;
        }
    }

    // Transform goal to vehicle-local coordinates
    double dx = goal.x - state.pos.x;
    double dy = goal.y - state.pos.y;
    double local_x =  dx * std::cos(state.heading) + dy * std::sin(state.heading);
    double local_y = -dx * std::sin(state.heading) + dy * std::cos(state.heading);

    // Pure pursuit curvature: kappa = 2 * y / L_d^2
    double ld_sq = local_x * local_x + local_y * local_y;
    if (ld_sq < 1e-6) ld_sq = 1e-6;
    double curvature = 2.0 * local_y / ld_sq;

    // Convert curvature to steering angle: delta = atan(kappa * L)
    double steering = std::atan(curvature * wheelbase_);

    // Simple proportional speed control - slow down in curves
    double abs_curv = std::abs(curvature);
    double desired_speed = target_speed_ / (1.0 + 5.0 * abs_curv);
    double throttle = 0.5 * (desired_speed - state.speed);

    return {steering, std::clamp(throttle, -1.0, 1.0)};
}
