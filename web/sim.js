// sim.js - JavaScript port of the C++ simulation engine
// This runs client-side. When WASM is compiled, it can be swapped in.

const Sim = (() => {
    // === Vector math ===
    const v2 = (x, y) => ({ x, y });
    const vadd = (a, b) => v2(a.x + b.x, a.y + b.y);
    const vsub = (a, b) => v2(a.x - b.x, a.y - b.y);
    const vscale = (a, s) => v2(a.x * s, a.y * s);
    const vdot = (a, b) => a.x * b.x + a.y * b.y;
    const vcross = (a, b) => a.x * b.y - a.y * b.x;
    const vnorm = (a) => Math.sqrt(a.x * a.x + a.y * a.y);
    const vnormalized = (a) => {
        const n = vnorm(a);
        return n > 1e-9 ? v2(a.x / n, a.y / n) : v2(0, 0);
    };

    // === Track generation ===
    function makeOval(width, height, numPoints) {
        const waypoints = [];
        const rx = width / 2, ry = height / 2;
        for (let i = 0; i < numPoints; i++) {
            const angle = (2 * Math.PI * i) / numPoints;
            waypoints.push(v2(rx * Math.cos(angle), ry * Math.sin(angle)));
        }
        return { waypoints, trackWidth: 8.0 };
    }

    function makeCircuit(numPoints) {
        const controlPoints = [
            v2(100, 0), v2(120, 20), v2(120, 60), v2(110, 80),
            v2(80, 90), v2(40, 85), v2(10, 70), v2(-20, 80),
            v2(-50, 70), v2(-60, 40), v2(-60, 0), v2(-50, -30),
            v2(-20, -50), v2(20, -55), v2(60, -50), v2(90, -30),
            v2(100, -10)
        ];
        const n = controlPoints.length;
        const ptsPerSeg = Math.max(2, Math.floor(numPoints / n));
        const waypoints = [];

        for (let i = 0; i < n; i++) {
            const p0 = controlPoints[(i - 1 + n) % n];
            const p1 = controlPoints[i];
            const p2 = controlPoints[(i + 1) % n];
            const p3 = controlPoints[(i + 2) % n];
            for (let j = 0; j < ptsPerSeg; j++) {
                const s = j / ptsPerSeg;
                const s2 = s * s, s3 = s2 * s;
                const b0 = -0.5 * s3 + s2 - 0.5 * s;
                const b1 = 1.5 * s3 - 2.5 * s2 + 1.0;
                const b2 = -1.5 * s3 + 2.0 * s2 + 0.5 * s;
                const b3 = 0.5 * s3 - 0.5 * s2;
                waypoints.push(v2(
                    b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
                    b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y
                ));
            }
        }
        return { waypoints, trackWidth: 10.0 };
    }

    function closestWaypoint(track, pos) {
        let best = 0, bestDist = Infinity;
        for (let i = 0; i < track.waypoints.length; i++) {
            const d = vnorm(vsub(track.waypoints[i], pos));
            if (d < bestDist) { bestDist = d; best = i; }
        }
        return best;
    }

    function getWaypoint(track, idx) {
        const n = track.waypoints.length;
        return track.waypoints[((idx % n) + n) % n];
    }

    function crossedFinish(track, prevPos, currPos) {
        if (track.waypoints.length < 2) return false;
        const finish = track.waypoints[0];
        const next = track.waypoints[1];
        const dir = vnormalized(vsub(next, finish));
        const dPrev = vdot(vsub(prevPos, finish), dir);
        const dCurr = vdot(vsub(currPos, finish), dir);
        if (dPrev < 0 && dCurr >= 0) {
            const normal = v2(-dir.y, dir.x);
            const lateral = Math.abs(vdot(vsub(currPos, finish), normal));
            return lateral < track.trackWidth;
        }
        return false;
    }

    // === Vehicle (bicycle model) ===
    const WHEELBASE = 2.5, MAX_STEERING = 0.5, MAX_SPEED = 15.0;
    const ACCEL_RATE = 6.0, BRAKE_RATE = 10.0, DRAG_COEFF = 0.02;

    function createVehicle(pos, heading) {
        return { pos: { ...pos }, heading, speed: 0, steering: 0, lapTime: 0, lapCount: 0 };
    }

    function updateVehicle(v, control, dt) {
        const steer = Math.max(-MAX_STEERING, Math.min(MAX_STEERING, control.steering));
        const throttle = Math.max(-1, Math.min(1, control.throttle));

        if (throttle >= 0) v.speed += throttle * ACCEL_RATE * dt;
        else v.speed += throttle * BRAKE_RATE * dt;

        v.speed -= DRAG_COEFF * v.speed * Math.abs(v.speed) * dt;
        v.speed = Math.max(0, Math.min(MAX_SPEED, v.speed));

        v.steering = steer;
        const beta = Math.atan2(Math.tan(steer) * 0.5, 1.0);
        v.pos.x += v.speed * Math.cos(v.heading + beta) * dt;
        v.pos.y += v.speed * Math.sin(v.heading + beta) * dt;
        v.heading += (v.speed / WHEELBASE) * Math.sin(beta) * 2.0 * dt;

        while (v.heading > Math.PI) v.heading -= 2 * Math.PI;
        while (v.heading < -Math.PI) v.heading += 2 * Math.PI;
        v.lapTime += dt;
    }

    // === Controllers ===
    function createPID(targetSpeed) {
        let integSteer = 0, prevErrSteer = 0, integSpeed = 0, prevErrSpeed = 0;
        return {
            name: 'PID',
            reset() { integSteer = prevErrSteer = integSpeed = prevErrSpeed = 0; },
            compute(state, track) {
                const closest = closestWaypoint(track, state.pos);
                const lookahead = (closest + 5) % track.waypoints.length;
                const target = getWaypoint(track, lookahead);
                const dx = target.x - state.pos.x, dy = target.y - state.pos.y;
                let headingErr = Math.atan2(dy, dx) - state.heading;
                while (headingErr > Math.PI) headingErr -= 2 * Math.PI;
                while (headingErr < -Math.PI) headingErr += 2 * Math.PI;

                const wp = getWaypoint(track, closest);
                const wpNext = getWaypoint(track, closest + 1);
                const trackDir = vnormalized(vsub(wpNext, wp));
                const cte = vcross(vsub(state.pos, wp), trackDir);
                const steerErr = headingErr - 0.3 * cte;

                integSteer = Math.max(-10, Math.min(10, integSteer + steerErr));
                const dSteer = steerErr - prevErrSteer;
                prevErrSteer = steerErr;
                const steering = 1.2 * steerErr + 0.01 * integSteer + 0.3 * dSteer;

                const speedErr = targetSpeed - state.speed;
                integSpeed = Math.max(-10, Math.min(10, integSpeed + speedErr));
                const dSpeed = speedErr - prevErrSpeed;
                prevErrSpeed = speedErr;
                const throttle = Math.max(-1, Math.min(1, 0.5 * speedErr + 0.05 * integSpeed + 0.1 * dSpeed));

                return { steering, throttle };
            }
        };
    }

    function createPurePursuit(targetSpeed, lookaheadDist) {
        return {
            name: 'Pure Pursuit',
            reset() {},
            compute(state, track) {
                const closest = closestWaypoint(track, state.pos);
                let goal = getWaypoint(track, closest);
                for (let i = 0; i < track.waypoints.length; i++) {
                    const wp = getWaypoint(track, closest + i);
                    if (vnorm(vsub(wp, state.pos)) >= lookaheadDist) { goal = wp; break; }
                }
                const dx = goal.x - state.pos.x, dy = goal.y - state.pos.y;
                const localX = dx * Math.cos(state.heading) + dy * Math.sin(state.heading);
                const localY = -dx * Math.sin(state.heading) + dy * Math.cos(state.heading);
                let ldSq = localX * localX + localY * localY;
                if (ldSq < 1e-6) ldSq = 1e-6;
                const curvature = 2.0 * localY / ldSq;
                const steering = Math.atan(curvature * WHEELBASE);
                const desiredSpeed = targetSpeed / (1.0 + 5.0 * Math.abs(curvature));
                const throttle = Math.max(-1, Math.min(1, 0.5 * (desiredSpeed - state.speed)));
                return { steering, throttle };
            }
        };
    }

    function createStanley(targetSpeed, kE) {
        return {
            name: 'Stanley',
            reset() {},
            compute(state, track) {
                const closest = closestWaypoint(track, state.pos);
                const wp = getWaypoint(track, closest);
                const wpNext = getWaypoint(track, closest + 1);
                const trackDir = vnormalized(vsub(wpNext, wp));
                const trackHeading = Math.atan2(trackDir.y, trackDir.x);
                let headingErr = trackHeading - state.heading;
                while (headingErr > Math.PI) headingErr -= 2 * Math.PI;
                while (headingErr < -Math.PI) headingErr += 2 * Math.PI;

                const crossTrack = vcross(vsub(state.pos, wp), trackDir);
                const cteCorr = Math.atan2(kE * crossTrack, state.speed + 1.0);
                const steering = headingErr + cteCorr;
                const absSteer = Math.abs(steering);
                let desiredSpeed = targetSpeed * (1.0 - 0.5 * absSteer / 0.5);
                desiredSpeed = Math.max(desiredSpeed, targetSpeed * 0.3);
                const throttle = Math.max(-1, Math.min(1, 0.5 * (desiredSpeed - state.speed)));
                return { steering, throttle };
            }
        };
    }

    function createMPC(targetSpeed, horizon, dt) {
        let predictedPath = [];
        return {
            name: 'MPC',
            reset() { predictedPath = []; },
            get predictedPath() { return predictedPath; },
            compute(state, track) {
                const nSteer = 15, nThrottle = 4;
                let bestCost = Infinity, bestSteer = 0, bestThrottle = 0.5, bestPath = [];

                for (let si = 0; si < nSteer; si++) {
                    const steer = -0.5 + (1.0 * si / (nSteer - 1));
                    for (let ti = 0; ti < nThrottle; ti++) {
                        const throttle = 0.0 + (1.0 * ti / (nThrottle - 1));
                        let cost = 0, s = { ...state, pos: { ...state.pos } };
                        const path = [];

                        for (let t = 0; t < horizon; t++) {
                            // Predict
                            if (throttle >= 0) s.speed += throttle * 6.0 * dt;
                            else s.speed += throttle * 10.0 * dt;
                            s.speed = Math.max(0, Math.min(15, s.speed));
                            const beta = Math.atan2(Math.tan(steer) * 0.5, 1.0);
                            s.pos.x += s.speed * Math.cos(s.heading + beta) * dt;
                            s.pos.y += s.speed * Math.sin(s.heading + beta) * dt;
                            s.heading += (s.speed / 2.5) * Math.sin(beta) * 2.0 * dt;
                            path.push({ ...s.pos });

                            const cl = closestWaypoint(track, s.pos);
                            const wp = getWaypoint(track, cl);
                            const dist = vnorm(vsub(s.pos, wp));
                            cost += dist * dist * 2.0;

                            const wpN = getWaypoint(track, cl + 1);
                            const td = vnormalized(vsub(wpN, wp));
                            let he = Math.atan2(td.y, td.x) - s.heading;
                            while (he > Math.PI) he -= 2 * Math.PI;
                            while (he < -Math.PI) he += 2 * Math.PI;
                            cost += he * he;
                            cost += (targetSpeed - s.speed) ** 2 * 0.5;
                            cost -= vdot(vsub(s.pos, wp), td) * 0.3;
                        }
                        cost += steer * steer * 5.0;
                        cost += Math.abs(steer - state.steering) * 3.0;

                        if (cost < bestCost) {
                            bestCost = cost;
                            bestSteer = steer;
                            bestThrottle = throttle;
                            bestPath = path;
                        }
                    }
                }
                predictedPath = bestPath;
                return { steering: bestSteer, throttle: bestThrottle };
            }
        };
    }

    // === Simulation ===
    function createSimulation(trackType, algoIndex, targetSpeed, sensorNoise) {
        const track = trackType === 0 ? makeOval(200, 120, 200) : makeCircuit(200);

        let controller;
        switch (algoIndex) {
            case 0: controller = createPID(targetSpeed); break;
            case 1: controller = createPurePursuit(targetSpeed, 12.0); break;
            case 2: controller = createStanley(targetSpeed, 1.0); break;
            case 3: controller = createMPC(targetSpeed, 15, 0.1); break;
            default: controller = createPID(targetSpeed); break;
        }

        const startPos = track.waypoints[0];
        const nextPos = track.waypoints[1];
        const startHeading = Math.atan2(nextPos.y - startPos.y, nextPos.x - startPos.x);
        const vehicle = createVehicle(startPos, startHeading);

        let simTime = 0, stepCount = 0, finished = false, lastComputeUs = 0;
        const dt = 0.016;
        const maxSteps = 10000;
        const history = [];

        function step() {
            if (finished) return history[history.length - 1];

            let noisyState = { ...vehicle, pos: { ...vehicle.pos } };
            if (sensorNoise > 0) {
                noisyState.pos.x += (Math.random() - 0.5) * 2 * sensorNoise;
                noisyState.pos.y += (Math.random() - 0.5) * 2 * sensorNoise;
            }

            const t0 = performance.now();
            const control = controller.compute(noisyState, track);
            const t1 = performance.now();
            lastComputeUs = (t1 - t0) * 1000;

            const prevPos = { ...vehicle.pos };
            updateVehicle(vehicle, control, dt);

            if (crossedFinish(track, prevPos, vehicle.pos) && simTime > 1.0) {
                finished = true;
            }

            const cl = closestWaypoint(track, vehicle.pos);
            const wp = getWaypoint(track, cl);
            const wpN = getWaypoint(track, cl + 1);
            const td = vnormalized(vsub(wpN, wp));
            const cte = vcross(vsub(vehicle.pos, wp), td);
            let he = Math.atan2(td.y, td.x) - vehicle.heading;
            while (he > Math.PI) he -= 2 * Math.PI;
            while (he < -Math.PI) he += 2 * Math.PI;

            simTime += dt;
            stepCount++;
            if (stepCount >= maxSteps) finished = true;

            const snap = {
                vehicle: { ...vehicle, pos: { ...vehicle.pos } },
                telemetry: {
                    velocity: vehicle.speed,
                    lapTime: vehicle.lapTime,
                    crossTrackError: cte,
                    headingError: he,
                    steeringAngle: vehicle.steering,
                    throttle: control.throttle,
                    closestWaypointIdx: cl
                },
                computeTimeUs: lastComputeUs,
                simTime,
                finished
            };
            history.push(snap);
            return snap;
        }

        return {
            step,
            get track() { return track; },
            get vehicle() { return vehicle; },
            get finished() { return finished; },
            get history() { return history; },
            get controller() { return controller; },
            get simTime() { return simTime; }
        };
    }

    return { createSimulation, makeOval, makeCircuit };
})();
