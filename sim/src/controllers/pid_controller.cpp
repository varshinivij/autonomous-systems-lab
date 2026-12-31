#include "pid_controller.h"
#include <cmath>
#include <algorithm>

PIDController::PIDController(double target_speed) : target_speed_(target_speed) {}

void PIDController::reset() {
    integral_steer_ = 0;
    prev_error_steer_ = 0;
    integral_speed_ = 0;
    prev_error_speed_ = 0;
}

ControlOutput PIDController::compute(const VehicleState& state, const Track& track) {
    // Find lookahead waypoint (a few ahead of closest)
    int closest = track.closest_waypoint(state.pos);
    int lookahead = (closest + 5) % track.size();
    Vec2 target = track.waypoint(lookahead);

    // Compute heading error
    double dx = target.x - state.pos.x;
    double dy = target.y - state.pos.y;
    double desired_heading = std::atan2(dy, dx);
    double heading_err = desired_heading - state.heading;
    while (heading_err > M_PI) heading_err -= 2.0 * M_PI;
    while (heading_err < -M_PI) heading_err += 2.0 * M_PI;

    // Cross-track error (signed distance from track line)
    Vec2 wp = track.waypoint(closest);
    Vec2 wp_next = track.waypoint(closest + 1);
    Vec2 track_dir = (wp_next - wp).normalized();
    double cte = (state.pos - wp).cross(track_dir);

    // Combined error for steering
    double steer_error = heading_err - 0.3 * cte;

    // Steering PID
    integral_steer_ += steer_error;
    integral_steer_ = std::clamp(integral_steer_, -10.0, 10.0);
    double d_steer = steer_error - prev_error_steer_;
    prev_error_steer_ = steer_error;

    double steering = kp_steer_ * steer_error
                    + ki_steer_ * integral_steer_
                    + kd_steer_ * d_steer;

    // Speed PID
    double speed_error = target_speed_ - state.speed;
    integral_speed_ += speed_error;
    integral_speed_ = std::clamp(integral_speed_, -10.0, 10.0);
    double d_speed = speed_error - prev_error_speed_;
    prev_error_speed_ = speed_error;

    double throttle = kp_speed_ * speed_error
                    + ki_speed_ * integral_speed_
                    + kd_speed_ * d_speed;

    return {steering, std::clamp(throttle, -1.0, 1.0)};
}
