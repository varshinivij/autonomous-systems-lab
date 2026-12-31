#pragma once

#include "types.h"

// Bicycle model for vehicle dynamics
class Vehicle {
public:
    Vehicle();

    void reset(Vec2 start_pos, double start_heading);
    void update(const ControlOutput& control, double dt);

    const VehicleState& state() const { return state_; }

    // Vehicle parameters
    static constexpr double WHEELBASE     = 2.5;    // meters
    static constexpr double MAX_STEERING  = 0.5;    // radians (~28 degrees)
    static constexpr double MAX_SPEED     = 15.0;   // m/s
    static constexpr double ACCEL_RATE    = 6.0;    // m/s^2
    static constexpr double BRAKE_RATE    = 10.0;   // m/s^2
    static constexpr double DRAG_COEFF    = 0.02;   // simple drag

private:
    VehicleState state_;
};
