#pragma once

#include "vehicle.h"
#include "track.h"
#include "controller.h"
#include "types.h"
#include <memory>
#include <vector>
#include <chrono>

struct SimConfig {
    double dt = 0.016;            // 60 Hz default
    double target_speed = 8.0;    // m/s
    double sensor_noise = 0.0;    // stddev of position noise
    int max_steps = 10000;
};

struct SimSnapshot {
    VehicleState vehicle;
    Telemetry telemetry;
    double sim_time;
};

class Simulation {
public:
    Simulation(const Track& track, std::unique_ptr<Controller> controller, SimConfig config);

    void reset();
    SimSnapshot step();
    bool is_finished() const;

    const Track& track() const { return track_; }
    const Vehicle& vehicle() const { return vehicle_; }
    const std::vector<SimSnapshot>& history() const { return history_; }

    // Performance metrics
    double compute_time_us() const { return last_compute_us_; }

private:
    Track track_;
    Vehicle vehicle_;
    std::unique_ptr<Controller> controller_;
    SimConfig config_;
    std::vector<SimSnapshot> history_;

    int step_count_ = 0;
    double sim_time_ = 0.0;
    double last_compute_us_ = 0.0;
    bool finished_ = false;
};
