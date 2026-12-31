#pragma once

#include <cmath>
#include <vector>

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;
    Vec2(double x, double y) : x(x), y(y) {}

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    double norm() const { return std::sqrt(x * x + y * y); }
    Vec2 normalized() const {
        double n = norm();
        return n > 1e-9 ? Vec2{x / n, y / n} : Vec2{0, 0};
    }
    double cross(const Vec2& o) const { return x * o.y - y * o.x; }
};

struct VehicleState {
    Vec2 pos;          // position in world coords (meters)
    double heading;    // radians, 0 = +x axis
    double speed;      // m/s
    double steering;   // steering angle (radians)
    double lap_time;   // seconds elapsed in current lap
    int lap_count;     // completed laps
};

struct ControlOutput {
    double steering;   // desired steering angle (radians)
    double throttle;   // -1.0 (full brake) to 1.0 (full throttle)
};

struct Telemetry {
    double velocity;
    double lap_time;
    double cross_track_error;
    double heading_error;
    double steering_angle;
    double throttle;
    int lap_count;
    int closest_waypoint_idx;
};
