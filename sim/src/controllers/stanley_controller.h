#pragma once

#include "controller.h"

class StanleyController : public Controller {
public:
    StanleyController(double target_speed = 8.0, double k_e = 1.0);
    ControlOutput compute(const VehicleState& state, const Track& track) override;
    std::string name() const override { return "Stanley"; }
    void reset() override {}

private:
    double target_speed_;
    double k_e_;  // cross-track error gain
    double k_soft_ = 1.0; // softening constant to avoid division by zero
};
