#include "stanley_controller.h"
#include <cmath>
#include <algorithm>

StanleyController::StanleyController(double target_speed, double k_e)
    : target_speed_(target_speed), k_e_(k_e) {}

ControlOutput StanleyController::compute(const VehicleState& state, const Track& track) {
    // Find closest waypoint
    int closest = track.closest_waypoint(state.pos);
    Vec2 wp = track.waypoint(closest);
    Vec2 wp_next = track.waypoint(closest + 1);

    // Track direction at closest point
    Vec2 track_dir = (wp_next - wp).normalized();
    double track_heading = std::atan2(track_dir.y, track_dir.x);

    // Heading error
    double heading_err = track_heading - state.heading;
    while (heading_err > M_PI) heading_err -= 2.0 * M_PI;
    while (heading_err < -M_PI) heading_err += 2.0 * M_PI;

    // Cross-track error (signed)
    Vec2 to_vehicle = state.pos - wp;
    double cross_track = to_vehicle.cross(track_dir);

    // Stanley control law: delta = heading_error + atan(k_e * cte / (speed + k_soft))
    double cte_correction = std::atan2(k_e_ * cross_track, state.speed + k_soft_);
    double steering = heading_err + cte_correction;

    // Speed control: slow down proportional to steering magnitude
    double abs_steer = std::abs(steering);
    double desired_speed = target_speed_ * (1.0 - 0.5 * abs_steer / 0.5);
    desired_speed = std::max(desired_speed, target_speed_ * 0.3);
    double throttle = 0.5 * (desired_speed - state.speed);

    return {steering, std::clamp(throttle, -1.0, 1.0)};
}
