#include "simulation.h"
#include "controllers/pid_controller.h"
#include "controllers/pure_pursuit.h"
#include "controllers/stanley_controller.h"
#include "controllers/mpc_controller.h"
#include <cstdio>
#include <memory>

void run_benchmark(const char* name, const Track& track, std::unique_ptr<Controller> ctrl) {
    SimConfig config;
    config.target_speed = 8.0;
    config.dt = 0.016;
    config.max_steps = 5000;

    Simulation sim(track, std::move(ctrl), config);

    double total_compute_us = 0;
    int steps = 0;

    while (!sim.is_finished()) {
        sim.step();
        total_compute_us += sim.compute_time_us();
        steps++;
    }

    auto& hist = sim.history();
    if (!hist.empty()) {
        auto& last = hist.back();
        double avg_compute = total_compute_us / steps;
        printf("%-15s | Lap: %7.2fs | Avg speed: %5.2f m/s | Avg ctrl: %6.1f us | Steps: %d\n",
               name, last.telemetry.lap_time, last.telemetry.velocity, avg_compute, steps);
    } else {
        printf("%-15s | No data (simulation failed to produce output)\n", name);
    }
}

int main() {
    printf("=== Autonomous Systems Lab - Algorithm Benchmark ===\n\n");

    Track track = Track::make_oval(200, 120, 200);
    printf("Track: Oval | Length: %.0f m | Waypoints: %d\n\n", track.total_length(), track.size());
    printf("%-15s | %-10s | %-16s | %-14s | %s\n", "Algorithm", "Lap Time", "Avg Speed", "Avg Ctrl Time", "Steps");
    printf("----------------|------------|------------------|----------------|------\n");

    run_benchmark("PID",          track, std::make_unique<PIDController>(8.0));
    run_benchmark("Pure Pursuit",  track, std::make_unique<PurePursuitController>(8.0, 12.0));
    run_benchmark("Stanley",       track, std::make_unique<StanleyController>(8.0, 1.0));
    run_benchmark("MPC",           track, std::make_unique<MPCController>(8.0, 15, 0.1));

    printf("\n=== Circuit Track ===\n\n");
    Track circuit = Track::make_circuit(200);
    printf("Track: Circuit | Length: %.0f m | Waypoints: %d\n\n", circuit.total_length(), circuit.size());
    printf("%-15s | %-10s | %-16s | %-14s | %s\n", "Algorithm", "Lap Time", "Avg Speed", "Avg Ctrl Time", "Steps");
    printf("----------------|------------|------------------|----------------|------\n");

    run_benchmark("PID",          circuit, std::make_unique<PIDController>(8.0));
    run_benchmark("Pure Pursuit",  circuit, std::make_unique<PurePursuitController>(8.0, 12.0));
    run_benchmark("Stanley",       circuit, std::make_unique<StanleyController>(8.0, 1.0));
    run_benchmark("MPC",           circuit, std::make_unique<MPCController>(8.0, 15, 0.1));

    return 0;
}
