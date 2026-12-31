#include "vehicle.h"
#include <algorithm>
#include <cmath>

Vehicle::Vehicle() {
    reset({0, 0}, 0);
}

void Vehicle::reset(Vec2 start_pos, double start_heading) {
    state_ = {};
    state_.pos = start_pos;
    state_.heading = start_heading;
    state_.speed = 0.0;
    state_.steering = 0.0;
    state_.lap_time = 0.0;
    state_.lap_count = 0;
}

void Vehicle::update(const ControlOutput& control, double dt) {
    // Clamp inputs
    double steer = std::clamp(control.steering, -MAX_STEERING, MAX_STEERING);
    double throttle = std::clamp(control.throttle, -1.0, 1.0);

    // Update speed (simple acceleration model)
    if (throttle >= 0) {
        state_.speed += throttle * ACCEL_RATE * dt;
    } else {
        state_.speed += throttle * BRAKE_RATE * dt;
    }

    // Apply drag
    state_.speed -= DRAG_COEFF * state_.speed * std::abs(state_.speed) * dt;
    state_.speed = std::clamp(state_.speed, 0.0, MAX_SPEED);

    // Bicycle model kinematics
    state_.steering = steer;
    double beta = std::atan2(std::tan(steer) * 0.5, 1.0); // slip angle at CG

    state_.pos.x += state_.speed * std::cos(state_.heading + beta) * dt;
    state_.pos.y += state_.speed * std::sin(state_.heading + beta) * dt;
    state_.heading += (state_.speed / WHEELBASE) * std::sin(beta) * 2.0 * dt;

    // Normalize heading to [-pi, pi]
    while (state_.heading > M_PI) state_.heading -= 2.0 * M_PI;
    while (state_.heading < -M_PI) state_.heading += 2.0 * M_PI;

    state_.lap_time += dt;
}
