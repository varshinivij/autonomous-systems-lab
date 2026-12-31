#pragma once

#include "controller.h"
#include <vector>

// Model Predictive Controller
// Uses a simplified prediction horizon and optimization
class MPCController : public Controller {
public:
    MPCController(double target_speed = 8.0, int horizon = 15, double dt = 0.1);
    ControlOutput compute(const VehicleState& state, const Track& track) override;
    std::string name() const override { return "MPC"; }
    void reset() override;

    // Expose predicted trajectory for visualization
    const std::vector<Vec2>& predicted_path() const { return predicted_path_; }

private:
    double target_speed_;
    int horizon_;
    double dt_;
    double wheelbase_ = 2.5;

    std::vector<Vec2> predicted_path_;

    struct Candidate {
        double steering;
        double throttle;
        double cost;
    };

    // Predict vehicle state forward using bicycle model
    VehicleState predict(const VehicleState& start, double steering, double throttle, double dt) const;

    // Evaluate cost of a trajectory against the track reference
    double evaluate_trajectory(const VehicleState& start, double steering, double throttle,
                               const Track& track, std::vector<Vec2>& path) const;
};
