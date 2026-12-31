#include "simulation.h"
#include <random>

Simulation::Simulation(const Track& track, std::unique_ptr<Controller> controller, SimConfig config)
    : track_(track), controller_(std::move(controller)), config_(config) {
    reset();
}

void Simulation::reset() {
    // Start at first waypoint, heading toward second
    Vec2 start = track_.waypoint(0);
    Vec2 next = track_.waypoint(1);
    Vec2 dir = next - start;
    double heading = std::atan2(dir.y, dir.x);

    vehicle_.reset(start, heading);
    controller_->reset();
    history_.clear();
    step_count_ = 0;
    sim_time_ = 0.0;
    finished_ = false;
}

SimSnapshot Simulation::step() {
    if (finished_) return history_.back();

    VehicleState vstate = vehicle_.state();

    // Optionally inject sensor noise
    VehicleState noisy_state = vstate;
    if (config_.sensor_noise > 0) {
        static std::mt19937 rng(42);
        std::normal_distribution<double> noise(0, config_.sensor_noise);
        noisy_state.pos.x += noise(rng);
        noisy_state.pos.y += noise(rng);
    }

    // Time the controller computation
    auto t0 = std::chrono::high_resolution_clock::now();
    ControlOutput control = controller_->compute(noisy_state, track_);
    auto t1 = std::chrono::high_resolution_clock::now();
    last_compute_us_ = std::chrono::duration<double, std::micro>(t1 - t0).count();

    Vec2 prev_pos = vstate.pos;
    vehicle_.update(control, config_.dt);
    VehicleState new_state = vehicle_.state();

    // Check lap completion
    if (track_.crossed_finish(prev_pos, new_state.pos) && sim_time_ > 1.0) {
        // Lap complete - for now just mark finished after 1 lap
        finished_ = true;
    }

    // Build telemetry
    int closest = track_.closest_waypoint(new_state.pos);
    Vec2 wp = track_.waypoint(closest);
    Vec2 wp_next = track_.waypoint(closest + 1);
    Vec2 track_dir = (wp_next - wp).normalized();
    Vec2 to_vehicle = new_state.pos - wp;

    double cross_track = to_vehicle.cross(track_dir);
    double desired_heading = std::atan2(track_dir.y, track_dir.x);
    double heading_err = desired_heading - new_state.heading;
    while (heading_err > M_PI) heading_err -= 2.0 * M_PI;
    while (heading_err < -M_PI) heading_err += 2.0 * M_PI;

    Telemetry telem{};
    telem.velocity = new_state.speed;
    telem.lap_time = new_state.lap_time;
    telem.cross_track_error = cross_track;
    telem.heading_error = heading_err;
    telem.steering_angle = new_state.steering;
    telem.throttle = control.throttle;
    telem.lap_count = new_state.lap_count;
    telem.closest_waypoint_idx = closest;

    sim_time_ += config_.dt;
    step_count_++;

    if (step_count_ >= config_.max_steps) finished_ = true;

    SimSnapshot snap{new_state, telem, sim_time_};
    history_.push_back(snap);
    return snap;
}

bool Simulation::is_finished() const {
    return finished_;
}
