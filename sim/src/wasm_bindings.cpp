#include "simulation.h"
#include "controllers/pid_controller.h"
#include "controllers/pure_pursuit.h"
#include "controllers/stanley_controller.h"
#include "controllers/mpc_controller.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif

#include <cstring>
#include <memory>

// Global simulation state
static std::unique_ptr<Simulation> g_sim;
static Track g_track;
static SimConfig g_config;

extern "C" {

EMSCRIPTEN_KEEPALIVE
void sim_init(int track_type, int algorithm, double target_speed, double sensor_noise) {
    // Create track
    if (track_type == 0) {
        g_track = Track::make_oval(200, 120, 200);
    } else {
        g_track = Track::make_circuit(200);
    }

    // Create controller
    std::unique_ptr<Controller> ctrl;
    switch (algorithm) {
        case 0: ctrl = std::make_unique<PIDController>(target_speed); break;
        case 1: ctrl = std::make_unique<PurePursuitController>(target_speed, 12.0); break;
        case 2: ctrl = std::make_unique<StanleyController>(target_speed, 1.0); break;
        case 3: ctrl = std::make_unique<MPCController>(target_speed, 15, 0.1); break;
        default: ctrl = std::make_unique<PIDController>(target_speed); break;
    }

    g_config.target_speed = target_speed;
    g_config.sensor_noise = sensor_noise;
    g_config.dt = 0.016;
    g_config.max_steps = 10000;

    g_sim = std::make_unique<Simulation>(g_track, std::move(ctrl), g_config);
}

EMSCRIPTEN_KEEPALIVE
int sim_step(double* out_data) {
    // out_data layout (14 doubles):
    // [0] pos_x, [1] pos_y, [2] heading, [3] speed,
    // [4] steering, [5] throttle, [6] lap_time, [7] cross_track_error,
    // [8] heading_error, [9] closest_wp_idx, [10] compute_time_us,
    // [11] sim_time, [12] is_finished, [13] lap_count
    if (!g_sim) return -1;
    if (g_sim->is_finished()) return 1;

    SimSnapshot snap = g_sim->step();

    out_data[0]  = snap.vehicle.pos.x;
    out_data[1]  = snap.vehicle.pos.y;
    out_data[2]  = snap.vehicle.heading;
    out_data[3]  = snap.vehicle.speed;
    out_data[4]  = snap.telemetry.steering_angle;
    out_data[5]  = snap.telemetry.throttle;
    out_data[6]  = snap.telemetry.lap_time;
    out_data[7]  = snap.telemetry.cross_track_error;
    out_data[8]  = snap.telemetry.heading_error;
    out_data[9]  = static_cast<double>(snap.telemetry.closest_waypoint_idx);
    out_data[10] = g_sim->compute_time_us();
    out_data[11] = snap.sim_time;
    out_data[12] = g_sim->is_finished() ? 1.0 : 0.0;
    out_data[13] = static_cast<double>(snap.telemetry.lap_count);

    return 0;
}

EMSCRIPTEN_KEEPALIVE
int sim_get_track(double* out_xy, int max_points) {
    int n = std::min(max_points, g_track.size());
    for (int i = 0; i < n; ++i) {
        const Vec2& wp = g_track.waypoint(i);
        out_xy[i * 2]     = wp.x;
        out_xy[i * 2 + 1] = wp.y;
    }
    return n;
}

EMSCRIPTEN_KEEPALIVE
double sim_get_track_width() {
    return g_track.track_width();
}

EMSCRIPTEN_KEEPALIVE
int sim_is_finished() {
    return g_sim && g_sim->is_finished() ? 1 : 0;
}

} // extern "C"
