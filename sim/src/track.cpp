#include "track.h"
#include <cmath>
#include <limits>

Track Track::make_oval(double width, double height, int num_points) {
    Track t;
    t.track_width_ = 8.0;
    double cx = 0, cy = 0;
    double rx = width / 2.0;
    double ry = height / 2.0;

    for (int i = 0; i < num_points; ++i) {
        double angle = 2.0 * M_PI * i / num_points;
        t.waypoints_.push_back({
            cx + rx * std::cos(angle),
            cy + ry * std::sin(angle)
        });
    }
    return t;
}

Track Track::make_circuit(int num_points) {
    Track t;
    t.track_width_ = 10.0;

    // A more interesting shape: rounded rectangle with chicanes
    // Define key control points, then interpolate
    std::vector<Vec2> control_points = {
        {100, 0}, {120, 20}, {120, 60}, {110, 80},
        {80, 90}, {40, 85}, {10, 70}, {-20, 80},
        {-50, 70}, {-60, 40}, {-60, 0}, {-50, -30},
        {-20, -50}, {20, -55}, {60, -50}, {90, -30},
        {100, -10}
    };

    // Catmull-Rom spline interpolation between control points
    int n = static_cast<int>(control_points.size());
    int pts_per_seg = num_points / n;
    if (pts_per_seg < 2) pts_per_seg = 2;

    for (int i = 0; i < n; ++i) {
        Vec2 p0 = control_points[(i - 1 + n) % n];
        Vec2 p1 = control_points[i];
        Vec2 p2 = control_points[(i + 1) % n];
        Vec2 p3 = control_points[(i + 2) % n];

        for (int j = 0; j < pts_per_seg; ++j) {
            double s = static_cast<double>(j) / pts_per_seg;
            double s2 = s * s;
            double s3 = s2 * s;

            // Catmull-Rom basis
            double b0 = -0.5 * s3 + s2 - 0.5 * s;
            double b1 =  1.5 * s3 - 2.5 * s2 + 1.0;
            double b2 = -1.5 * s3 + 2.0 * s2 + 0.5 * s;
            double b3 =  0.5 * s3 - 0.5 * s2;

            t.waypoints_.push_back({
                b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
                b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y
            });
        }
    }

    return t;
}

int Track::closest_waypoint(const Vec2& pos) const {
    int best = 0;
    double best_dist = std::numeric_limits<double>::max();
    for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
        double d = (waypoints_[i] - pos).norm();
        if (d < best_dist) {
            best_dist = d;
            best = i;
        }
    }
    return best;
}

const Vec2& Track::waypoint(int idx) const {
    int n = static_cast<int>(waypoints_.size());
    return waypoints_[((idx % n) + n) % n];
}

bool Track::crossed_finish(const Vec2& prev_pos, const Vec2& curr_pos) const {
    if (waypoints_.empty()) return false;

    // Simple check: did we cross the line from waypoint[0] perpendicular to track direction
    Vec2 finish = waypoints_[0];
    Vec2 next = waypoints_[1 % waypoints_.size()];
    Vec2 dir = (next - finish).normalized();
    Vec2 normal = {-dir.y, dir.x};

    double d_prev = (prev_pos - finish).dot(dir);
    double d_curr = (curr_pos - finish).dot(dir);

    // Crossed if signs differ and we're close to the finish line
    if (d_prev < 0 && d_curr >= 0) {
        double lateral = std::abs((curr_pos - finish).dot(normal));
        return lateral < track_width_;
    }
    return false;
}

double Track::total_length() const {
    double len = 0;
    for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
        int next = (i + 1) % waypoints_.size();
        len += (waypoints_[next] - waypoints_[i]).norm();
    }
    return len;
}
