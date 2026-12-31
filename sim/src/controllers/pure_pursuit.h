#pragma once

#include "controller.h"

class PurePursuitController : public Controller {
public:
    PurePursuitController(double target_speed = 8.0, double lookahead_dist = 10.0);
    ControlOutput compute(const VehicleState& state, const Track& track) override;
    std::string name() const override { return "Pure Pursuit"; }
    void reset() override {}

private:
    double target_speed_;
    double lookahead_dist_;
    double wheelbase_ = 2.5;
};
