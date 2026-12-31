# Autonomous Systems Lab

An interactive engineering playground for autonomous vehicle control algorithms, built with C++17 and rendered in the browser.

**[Live Demo](https://varshinivijay.github.io/autonomous-systems-lab/)** (coming soon)

## What This Is

A from-scratch autonomous driving simulator that implements four control algorithms in C++ and visualizes them racing on a track in real time. Beyond the racing, it exposes the underlying **systems engineering**: Linux process architecture, IPC mechanisms, real-time scheduling, and sensor-to-actuator pipeline latencies.

## Algorithms

| Algorithm | Approach |
|-----------|----------|
| **PID** | Dual PID loops for steering (heading + cross-track error) and speed |
| **Pure Pursuit** | Geometric path follower with adaptive lookahead distance |
| **Stanley** | Front-axle cross-track error correction (Stanford Racing Team) |
| **MPC** | Sampling-based Model Predictive Control with 15-step prediction horizon |

## Architecture

```
sim/                    # C++17 simulation engine
├── include/            # Headers: types, vehicle, track, controller, simulation
├── src/
│   ├── vehicle.cpp     # Bicycle model dynamics
│   ├── track.cpp       # Catmull-Rom spline track generation
│   ├── simulation.cpp  # Main simulation loop with telemetry
│   ├── wasm_bindings.cpp  # Emscripten/WASM C bindings
│   ├── main.cpp        # Native benchmark runner
│   └── controllers/
│       ├── pid_controller.cpp
│       ├── pure_pursuit.cpp
│       ├── stanley_controller.cpp
│       └── mpc_controller.cpp
web/                    # Browser frontend
├── index.html          # Three-tab layout
├── style.css           # Dark technical theme
├── sim.js              # JS port of C++ engine (runs without WASM)
├── renderer.js         # Canvas-based track/vehicle rendering
└── app.js              # UI logic, benchmark runner, systems visualization
```

## Build & Run

### Native benchmark

```bash
make run
```

### Web (local dev server)

```bash
make serve
# Open http://localhost:8000
```

### WebAssembly (requires Emscripten)

```bash
make wasm
make serve
```

## Technical Highlights

- **Bicycle model** vehicle dynamics with realistic steering geometry
- **Catmull-Rom spline** interpolation for smooth track generation
- **Model Predictive Control** with configurable prediction horizon and cost weights
- **Controller timing instrumentation** (microsecond-precision `std::chrono`)
- **Linux systems visualization**: process trees, IPC channels, memory maps, real-time scheduling
- **Sensor-to-actuator pipeline** latency breakdown with animated jitter
- **Zero dependencies** — no React, no Three.js, no charting library. Pure C++, HTML Canvas, vanilla JS.
