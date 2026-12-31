#pragma once

#include "types.h"
#include <string>

class Track {
public:
    // Generate a default oval-ish racing track
    static Track make_oval(double width, double height, int num_points);
    // Generate a more complex track with chicanes
    static Track make_circuit(int num_points);

    const std::vector<Vec2>& waypoints() const { return waypoints_; }
    double track_width() const { return track_width_; }
    int size() const { return static_cast<int>(waypoints_.size()); }

    // Find the closest waypoint index to a position
    int closest_waypoint(const Vec2& pos) const;

    // Get a waypoint with wrapping
    const Vec2& waypoint(int idx) const;

    // Check if position has crossed the finish line (waypoint 0)
    bool crossed_finish(const Vec2& prev_pos, const Vec2& curr_pos) const;

    // Total track length
    double total_length() const;

private:
    std::vector<Vec2> waypoints_;
    double track_width_ = 8.0; // meters
};
