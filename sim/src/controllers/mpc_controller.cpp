#include "mpc_controller.h"
#include <cmath>
#include <algorithm>
#include <limits>

MPCController::MPCController(double target_speed, int horizon, double dt)
    : target_speed_(target_speed), horizon_(horizon), dt_(dt) {}

void MPCController::reset() {
    predicted_path_.clear();
}

VehicleState MPCController::predict(const VehicleState& start, double steering, double throttle, double dt) const {
    VehicleState s = start;

    // Update speed
    if (throttle >= 0) {
        s.speed += throttle * 6.0 * dt;
    } else {
        s.speed += throttle * 10.0 * dt;
    }
    s.speed = std::clamp(s.speed, 0.0, 15.0);

    // Bicycle model
    double beta = std::atan2(std::tan(steering) * 0.5, 1.0);
    s.pos.x += s.speed * std::cos(s.heading + beta) * dt;
    s.pos.y += s.speed * std::sin(s.heading + beta) * dt;
    s.heading += (s.speed / wheelbase_) * std::sin(beta) * 2.0 * dt;

    while (s.heading > M_PI) s.heading -= 2.0 * M_PI;
    while (s.heading < -M_PI) s.heading += 2.0 * M_PI;

    return s;
}

double MPCController::evaluate_trajectory(const VehicleState& start, double steering, double throttle,
                                           const Track& track, std::vector<Vec2>& path) const {
    double cost = 0.0;
    VehicleState s = start;
    path.clear();

    for (int t = 0; t < horizon_; ++t) {
        s = predict(s, steering, throttle, dt_);
        path.push_back(s.pos);

        // Cross-track error cost
        int closest = track.closest_waypoint(s.pos);
        Vec2 wp = track.waypoint(closest);
        double dist = (s.pos - wp).norm();
        cost += dist * dist * 2.0;

        // Heading alignment cost
        Vec2 wp_next = track.waypoint(closest + 1);
        Vec2 track_dir = (wp_next - wp).normalized();
        double track_heading = std::atan2(track_dir.y, track_dir.x);
        double heading_err = track_heading - s.heading;
        while (heading_err > M_PI) heading_err -= 2.0 * M_PI;
        while (heading_err < -M_PI) heading_err += 2.0 * M_PI;
        cost += heading_err * heading_err * 1.0;

        // Speed tracking cost
        double speed_err = target_speed_ - s.speed;
        cost += speed_err * speed_err * 0.5;

        // Progress reward (negative cost for moving forward along track)
        double progress = (s.pos - wp).dot(track_dir);
        cost -= progress * 0.3;
    }

    // Penalize large steering
    cost += steering * steering * 5.0;
    // Penalize steering changes (smoothness)
    cost += std::abs(steering - start.steering) * 3.0;

    return cost;
}

ControlOutput MPCController::compute(const VehicleState& state, const Track& track) {
    // Sample candidate steering and throttle values
    // This is a sampling-based MPC (practical for real-time use)
    const int n_steer = 21;
    const int n_throttle = 5;

    double best_cost = std::numeric_limits<double>::max();
    double best_steering = 0.0;
    double best_throttle = 0.5;
    std::vector<Vec2> best_path;

    for (int si = 0; si < n_steer; ++si) {
        double steering = -0.5 + (1.0 * si / (n_steer - 1));

        for (int ti = 0; ti < n_throttle; ++ti) {
            double throttle = 0.0 + (1.0 * ti / (n_throttle - 1));

            std::vector<Vec2> path;
            double cost = evaluate_trajectory(state, steering, throttle, track, path);

            if (cost < best_cost) {
                best_cost = cost;
                best_steering = steering;
                best_throttle = throttle;
                best_path = std::move(path);
            }
        }
    }

    predicted_path_ = std::move(best_path);
    return {best_steering, best_throttle};
}
