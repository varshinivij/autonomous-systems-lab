#pragma once

#include "types.h"
#include "track.h"
#include <string>

// Abstract base class for all controllers
class Controller {
public:
    virtual ~Controller() = default;
    virtual ControlOutput compute(const VehicleState& state, const Track& track) = 0;
    virtual std::string name() const = 0;
    virtual void reset() = 0;
};
