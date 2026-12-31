#pragma once

#include "controller.h"

class PIDController : public Controller {
public:
    PIDController(double target_speed = 8.0);
    ControlOutput compute(const VehicleState& state, const Track& track) override;
    std::string name() const override { return "PID"; }
    void reset() override;

private:
    double target_speed_;

    // Steering PID
    double kp_steer_ = 1.2;
    double ki_steer_ = 0.01;
    double kd_steer_ = 0.3;
    double integral_steer_ = 0.0;
    double prev_error_steer_ = 0.0;

    // Speed PID
    double kp_speed_ = 0.5;
    double ki_speed_ = 0.05;
    double kd_speed_ = 0.1;
    double integral_speed_ = 0.0;
    double prev_error_speed_ = 0.0;
};
