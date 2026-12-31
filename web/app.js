// app.js - Main application logic

(() => {
    // === State ===
    let sim = null;
    let running = false;
    let animFrame = null;
    let selectedAlgo = 0;
    let selectedTrack = 0;
    let targetSpeed = 8.0;
    let sensorNoise = 0.0;
    const algoNames = ['PID', 'Pure Pursuit', 'Stanley', 'MPC'];

    // === DOM refs ===
    const canvas = document.getElementById('race-canvas');
    const btnStart = document.getElementById('btn-start');
    const btnReset = document.getElementById('btn-reset');
    const speedSlider = document.getElementById('speed-slider');
    const noiseSlider = document.getElementById('noise-slider');
    const speedVal = document.getElementById('speed-val');
    const noiseVal = document.getElementById('noise-val');

    // Telemetry
    const telemVelocity = document.getElementById('telem-velocity');
    const telemLaptime = document.getElementById('telem-laptime');
    const telemLatency = document.getElementById('telem-latency');
    const telemCte = document.getElementById('telem-cte');
    const telemSteering = document.getElementById('telem-steering');
    const telemThrottle = document.getElementById('telem-throttle');

    // === Init ===
    Renderer.init(canvas);

    // === Tab switching ===
    document.querySelectorAll('.tab').forEach(tab => {
        tab.addEventListener('click', () => {
            document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
            document.querySelectorAll('.tab-content').forEach(c => c.classList.remove('active'));
            tab.classList.add('active');
            document.getElementById('tab-' + tab.dataset.tab).classList.add('active');
            if (tab.dataset.tab === 'race') Renderer.resize();
        });
    });

    // === Algorithm selection ===
    document.getElementById('algo-select').addEventListener('click', (e) => {
        const btn = e.target.closest('.algo-btn');
        if (!btn) return;
        document.querySelectorAll('#algo-select .algo-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        selectedAlgo = parseInt(btn.dataset.algo);
    });

    // === Track selection ===
    document.getElementById('track-select').addEventListener('click', (e) => {
        const btn = e.target.closest('.algo-btn');
        if (!btn) return;
        document.querySelectorAll('#track-select .algo-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        selectedTrack = parseInt(btn.dataset.track);
    });

    // === Sliders ===
    speedSlider.addEventListener('input', () => {
        targetSpeed = parseFloat(speedSlider.value);
        speedVal.textContent = targetSpeed.toFixed(1);
    });
    noiseSlider.addEventListener('input', () => {
        sensorNoise = parseFloat(noiseSlider.value);
        noiseVal.textContent = sensorNoise.toFixed(1);
    });

    // === Start / Reset ===
    btnStart.addEventListener('click', () => {
        if (running) {
            stopSim();
        } else {
            startSim();
        }
    });

    btnReset.addEventListener('click', () => {
        stopSim();
        sim = null;
        Renderer.resetTrail();
        // Draw empty track
        const tempSim = Sim.createSimulation(selectedTrack, selectedAlgo, targetSpeed, sensorNoise);
        Renderer.setCamera(0, 0, selectedTrack === 0 ? 2.5 : 3.0);
        Renderer.render(tempSim, algoNames[selectedAlgo]);
        resetTelemetry();
    });

    function startSim() {
        sim = Sim.createSimulation(selectedTrack, selectedAlgo, targetSpeed, sensorNoise);
        Renderer.resetTrail();
        running = true;
        btnStart.textContent = 'PAUSE';
        btnStart.style.background = '#ef4444';
        Renderer.setCamera(0, 0, selectedTrack === 0 ? 2.5 : 3.0);
        loop();
    }

    function stopSim() {
        running = false;
        if (animFrame) cancelAnimationFrame(animFrame);
        animFrame = null;
        btnStart.textContent = 'START';
        btnStart.style.background = '';
    }

    function resetTelemetry() {
        telemVelocity.textContent = '0.00';
        telemLaptime.textContent = '0.00';
        telemLatency.textContent = '0.0';
        telemCte.textContent = '0.00';
        telemSteering.textContent = '0.00';
        telemThrottle.textContent = '0.00';
    }

    // === Simulation loop ===
    function loop() {
        if (!running || !sim) return;

        // Run multiple sim steps per frame for speed
        const stepsPerFrame = 3;
        for (let i = 0; i < stepsPerFrame; i++) {
            if (sim.finished) break;
            const snap = sim.step();
            Renderer.addTrailPoint(snap.vehicle.pos);
        }

        // Update telemetry
        const h = sim.history;
        if (h.length > 0) {
            const last = h[h.length - 1];
            telemVelocity.textContent = last.telemetry.velocity.toFixed(2);
            telemLaptime.textContent = last.telemetry.lapTime.toFixed(2);
            telemLatency.textContent = last.computeTimeUs.toFixed(1);
            telemCte.textContent = last.telemetry.crossTrackError.toFixed(2);
            telemSteering.textContent = last.telemetry.steeringAngle.toFixed(2);
            telemThrottle.textContent = last.telemetry.throttle.toFixed(2);
        }

        // Follow vehicle with camera (smooth)
        const vp = sim.vehicle.pos;
        const cam = { x: Renderer._camX || 0, y: Renderer._camY || 0 };
        Renderer.setCamera(
            cam.x + (vp.x - cam.x) * 0.05,
            cam.y + (vp.y - cam.y) * 0.05
        );
        Renderer._camX = cam.x + (vp.x - cam.x) * 0.05;
        Renderer._camY = cam.y + (vp.y - cam.y) * 0.05;

        Renderer.render(sim, algoNames[selectedAlgo]);

        if (sim.finished) {
            running = false;
            btnStart.textContent = 'FINISHED';
            btnStart.style.background = '#10b981';
            return;
        }

        animFrame = requestAnimationFrame(loop);
    }

    // === Systems tab: process detail ===
    const processDetails = {
        sensor: {
            title: 'sensor_proc (PID 1001)',
            code: `// sensor_proc.c - Hardware Abstraction Layer
#include <pthread.h>
#include <sys/mman.h>

typedef struct {
    float range[360];     // LiDAR scan data
    uint64_t timestamp;   // nanosecond timestamp
    pthread_mutex_t lock; // shared memory mutex
} lidar_data_t;

typedef struct {
    uint8_t frame[640*480*3]; // RGB camera frame
    uint64_t timestamp;
    sem_t ready;              // semaphore for new frame
} camera_data_t;

// Shared memory region for IPC
static lidar_data_t* shm_lidar;
static camera_data_t* shm_camera;

void* lidar_reader_thread(void* arg) {
    // Maps to /dev/lidar0 or simulated device
    int fd = open("/dev/lidar0", O_RDONLY);
    struct sched_param param = { .sched_priority = 80 };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);

    while (running) {
        read(fd, shm_lidar->range, sizeof(shm_lidar->range));
        shm_lidar->timestamp = clock_gettime_ns();
        pthread_mutex_unlock(&shm_lidar->lock);
        usleep(1000); // 1kHz scan rate
    }
}`,
            ipc: 'POSIX shared memory (/dev/shm/lidar_data, /dev/shm/camera_data)\npthread_mutex for synchronization\nReal-time priority: SCHED_FIFO (priority 80)',
            memory: 'Text:  12 KB (code)\nData:  518 KB (LiDAR buffer + camera frame)\nStack: 128 KB per thread (2 threads)\nHeap:  256 KB (ring buffers)\nTotal: ~1.0 MB RSS'
        },
        perception: {
            title: 'perception_proc (PID 1002)',
            code: `// perception_proc.c - Object Detection Pipeline
#include <stdlib.h>
#include <math.h>

typedef struct {
    float x, y;        // position in vehicle frame
    float vx, vy;      // estimated velocity
    float confidence;   // detection confidence [0,1]
    int class_id;       // 0=car, 1=pedestrian, 2=obstacle
} detected_object_t;

#define MAX_OBJECTS 64

// Simple clustering on LiDAR point cloud
int detect_objects(const float* ranges, int n_points,
                   detected_object_t* objects) {
    int n_objects = 0;
    float cluster_thresh = 0.5f; // meters

    // DBSCAN-style clustering
    int* labels = calloc(n_points, sizeof(int));
    int current_label = 1;

    for (int i = 0; i < n_points && n_objects < MAX_OBJECTS; i++) {
        if (labels[i] != 0 || ranges[i] > 50.0f) continue;
        // BFS to find cluster
        float cx = 0, cy = 0;
        int count = 0;
        // ... clustering logic ...
        objects[n_objects++] = (detected_object_t){
            .x = cx / count, .y = cy / count,
            .confidence = fminf(1.0f, count / 10.0f)
        };
    }
    free(labels);
    return n_objects;
}`,
            ipc: 'Reads: /dev/shm/lidar_data (shared memory, reader lock)\nWrites: /dev/shm/detected_objects (shared memory)\nPublishes: UNIX domain socket /tmp/perception.sock',
            memory: 'Text:  48 KB (code + ML weights placeholder)\nData:  2.1 MB (point cloud buffers)\nStack: 256 KB per thread (2 threads)\nHeap:  5.8 MB (clustering workspace)\nTotal: ~8.4 MB RSS'
        },
        planning: {
            title: 'planning_proc (PID 1003)',
            code: `// planning_proc.c - Trajectory Optimization
#include <math.h>

typedef struct {
    float x, y;       // waypoint position
    float speed;      // target speed at waypoint
    float curvature;  // path curvature
} trajectory_point_t;

#define HORIZON 50

// Optimize trajectory considering obstacles and track limits
void optimize_trajectory(
    const detected_object_t* objects, int n_obj,
    const float* track_waypoints, int n_wp,
    float vehicle_x, float vehicle_y, float vehicle_heading,
    trajectory_point_t* trajectory)
{
    // Cost function weights
    const float w_track    = 2.0f;  // stay on track
    const float w_obstacle = 10.0f; // avoid obstacles
    const float w_smooth   = 1.5f;  // trajectory smoothness
    const float w_speed    = 0.5f;  // speed tracking

    // Gradient descent on trajectory waypoints
    for (int iter = 0; iter < 20; iter++) {
        for (int i = 1; i < HORIZON - 1; i++) {
            float grad_x = 0, grad_y = 0;
            // Track cost gradient
            // ... optimization loop ...
            trajectory[i].x -= 0.01f * grad_x;
            trajectory[i].y -= 0.01f * grad_y;
        }
    }
}`,
            ipc: 'Reads: /dev/shm/detected_objects, /dev/shm/vehicle_state\nWrites: /dev/shm/planned_trajectory\nTimer: CLOCK_MONOTONIC (20ms planning cycle)',
            memory: 'Text:  32 KB\nData:  1.2 MB (trajectory buffers)\nStack: 256 KB\nHeap:  2.7 MB (optimization workspace)\nTotal: ~4.2 MB RSS'
        },
        control: {
            title: 'control_proc (PID 1004)',
            code: `// control_proc.c - Real-time Vehicle Control
#include <pthread.h>
#include <time.h>

typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
} pid_state_t;

// Control loop runs at 1kHz with SCHED_FIFO
void* control_thread(void* arg) {
    struct sched_param param = { .sched_priority = 95 };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);

    // Lock memory to prevent page faults
    mlockall(MCL_CURRENT | MCL_FUTURE);

    pid_state_t steer_pid = { .kp=1.2, .ki=0.01, .kd=0.3 };
    pid_state_t speed_pid = { .kp=0.5, .ki=0.05, .kd=0.1 };

    struct timespec next_wake;
    clock_gettime(CLOCK_MONOTONIC, &next_wake);

    while (running) {
        // Read planned trajectory from shared memory
        trajectory_point_t target;
        pthread_mutex_lock(&shm_trajectory->lock);
        target = shm_trajectory->points[0];
        pthread_mutex_unlock(&shm_trajectory->lock);

        // Compute control outputs
        float steer = pid_compute(&steer_pid, heading_error, dt);
        float throttle = pid_compute(&speed_pid, speed_error, dt);

        // Write to motor controller
        write_motor_command(steer, throttle);

        // Precise sleep to maintain 1kHz loop
        next_wake.tv_nsec += 1000000; // 1ms
        if (next_wake.tv_nsec >= 1000000000) {
            next_wake.tv_sec++;
            next_wake.tv_nsec -= 1000000000;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wake, NULL);
    }
}`,
            ipc: 'Reads: /dev/shm/planned_trajectory\nWrites: /dev/motor_ctrl (device file)\nPriority: SCHED_FIFO 95 (highest user-space)\nMemory: mlockall() to prevent page faults',
            memory: 'Text:  8 KB\nData:  512 B (PID state)\nStack: 128 KB (2 threads)\nHeap:  1.6 MB (command buffers)\nTotal: ~1.8 MB RSS'
        },
        telemetry: {
            title: 'telemetry_proc (PID 1005)',
            code: `// telemetry_proc.c - Monitoring & Web Dashboard
#include <sys/socket.h>
#include <netinet/in.h>

typedef struct {
    uint64_t timestamp;
    float cpu_percent[5];     // per-process CPU
    float mem_mb[5];          // per-process memory
    float pipeline_latency_us;
    float control_loop_jitter_us;
    uint32_t messages_per_sec;
} system_metrics_t;

// Read /proc/<pid>/stat for CPU usage
float read_cpu_usage(pid_t pid) {
    char path[64];
    snprintf(path, sizeof(path), "/proc/%d/stat", pid);
    FILE* f = fopen(path, "r");
    unsigned long utime, stime;
    // ... parse stat file ...
    fclose(f);
    return (float)(utime + stime) / sysconf(_SC_CLK_TCK);
}

// WebSocket server for browser dashboard
void* websocket_thread(void* arg) {
    int sockfd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(8080),
        .sin_addr.s_addr = INADDR_ANY
    };
    bind(sockfd, (struct sockaddr*)&addr, sizeof(addr));
    listen(sockfd, 5);

    while (running) {
        int client = accept(sockfd, NULL, NULL);
        // Upgrade to WebSocket, stream metrics JSON
        // at 10Hz to connected browsers
    }
}`,
            ipc: 'Reads: /proc/<pid>/stat (all process metrics)\nReads: /dev/shm/* (all shared memory segments)\nServes: WebSocket on port 8080\nSampling: 100Hz internal, 10Hz to dashboard',
            memory: 'Text:  16 KB\nData:  256 B (metrics buffer)\nStack: 128 KB\nHeap:  768 KB (WebSocket buffers)\nTotal: ~1.2 MB RSS'
        }
    };

    document.querySelectorAll('.process[data-detail]').forEach(proc => {
        proc.addEventListener('click', () => {
            const key = proc.dataset.detail;
            const detail = processDetails[key];
            if (!detail) return;

            document.getElementById('detail-content').classList.remove('hidden');
            document.querySelector('.detail-hint').classList.add('hidden');
            document.getElementById('detail-title').textContent = detail.title;
            document.getElementById('detail-code').textContent = detail.code;
            document.getElementById('detail-ipc').textContent = detail.ipc;
            document.getElementById('detail-memory').textContent = detail.memory;

            // Highlight selected process
            document.querySelectorAll('.process[data-detail]').forEach(p => {
                p.style.borderColor = '';
            });
            proc.style.borderColor = '#22d3ee';
        });
    });

    // === Benchmark tab ===
    document.getElementById('bench-track-select').addEventListener('click', (e) => {
        const btn = e.target.closest('.algo-btn');
        if (!btn) return;
        document.querySelectorAll('#bench-track-select .algo-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
    });

    document.getElementById('btn-benchmark').addEventListener('click', runBenchmark);

    async function runBenchmark() {
        const trackType = parseInt(document.querySelector('#bench-track-select .algo-btn.active').dataset.track);
        const progressEl = document.getElementById('bench-progress');
        const resultsEl = document.getElementById('bench-results');
        const fillEl = document.getElementById('bench-progress-fill');
        const textEl = document.getElementById('bench-progress-text');

        progressEl.classList.remove('hidden');
        resultsEl.classList.add('hidden');

        const results = [];

        for (let algo = 0; algo < 4; algo++) {
            textEl.textContent = `Running ${algoNames[algo]}...`;
            fillEl.style.width = `${(algo / 4) * 100}%`;

            await new Promise(resolve => setTimeout(resolve, 50)); // yield to UI

            const benchSim = Sim.createSimulation(trackType, algo, 8.0, 0);
            let totalComputeUs = 0, maxCte = 0, steeringChanges = 0, lastSteer = 0;

            while (!benchSim.finished) {
                const snap = benchSim.step();
                totalComputeUs += snap.computeTimeUs;
                maxCte = Math.max(maxCte, Math.abs(snap.telemetry.crossTrackError));
                steeringChanges += Math.abs(snap.telemetry.steeringAngle - lastSteer);
                lastSteer = snap.telemetry.steeringAngle;
            }

            const h = benchSim.history;
            const last = h[h.length - 1];
            const avgSpeed = h.reduce((s, snap) => s + snap.telemetry.velocity, 0) / h.length;
            const smoothness = steeringChanges / h.length;

            results.push({
                name: algoNames[algo],
                lapTime: last.telemetry.lapTime,
                avgSpeed,
                maxCte,
                avgLatency: totalComputeUs / h.length,
                smoothness,
                speedProfile: h.filter((_, i) => i % 10 === 0).map(s => s.telemetry.velocity)
            });
        }

        fillEl.style.width = '100%';
        textEl.textContent = 'Complete!';

        // Find bests
        const bestLap = Math.min(...results.map(r => r.lapTime));
        const bestSpeed = Math.max(...results.map(r => r.avgSpeed));
        const bestCte = Math.min(...results.map(r => r.maxCte));
        const bestLatency = Math.min(...results.map(r => r.avgLatency));
        const bestSmooth = Math.min(...results.map(r => r.smoothness));

        // Fill table
        const tbody = document.getElementById('bench-tbody');
        tbody.innerHTML = '';
        for (const r of results) {
            const tr = document.createElement('tr');
            tr.innerHTML = `
                <td style="color: #22d3ee; font-weight: 600">${r.name}</td>
                <td class="${r.lapTime === bestLap ? 'best' : ''}">${r.lapTime.toFixed(2)}s</td>
                <td class="${r.avgSpeed === bestSpeed ? 'best' : ''}">${r.avgSpeed.toFixed(2)} m/s</td>
                <td class="${r.maxCte === bestCte ? 'best' : ''}">${r.maxCte.toFixed(2)} m</td>
                <td class="${r.avgLatency === bestLatency ? 'best' : ''}">${r.avgLatency.toFixed(1)} &mu;s</td>
                <td class="${r.smoothness === bestSmooth ? 'best' : ''}">${r.smoothness.toFixed(4)}</td>
            `;
            tbody.appendChild(tr);
        }

        // Draw charts
        drawBarChart('chart-laptime', results.map(r => r.name), results.map(r => r.lapTime), 's');
        drawSpeedChart('chart-speed', results);

        setTimeout(() => {
            progressEl.classList.add('hidden');
            resultsEl.classList.remove('hidden');
        }, 500);
    }

    function drawBarChart(canvasId, labels, values, unit) {
        const c = document.getElementById(canvasId);
        const ctx = c.getContext('2d');
        ctx.clearRect(0, 0, c.width, c.height);

        const colors = ['#ef4444', '#f59e0b', '#10b981', '#a78bfa'];
        const maxVal = Math.max(...values) * 1.2;
        const barWidth = 60;
        const gap = (c.width - labels.length * barWidth) / (labels.length + 1);

        for (let i = 0; i < labels.length; i++) {
            const x = gap + i * (barWidth + gap);
            const h = (values[i] / maxVal) * (c.height - 50);
            const y = c.height - 30 - h;

            ctx.fillStyle = colors[i];
            ctx.fillRect(x, y, barWidth, h);

            ctx.fillStyle = '#94a3b8';
            ctx.font = '10px "JetBrains Mono", monospace';
            ctx.textAlign = 'center';
            ctx.fillText(labels[i], x + barWidth / 2, c.height - 10);
            ctx.fillStyle = '#e2e8f0';
            ctx.fillText(`${values[i].toFixed(1)}${unit}`, x + barWidth / 2, y - 8);
        }
    }

    function drawSpeedChart(canvasId, results) {
        const c = document.getElementById(canvasId);
        const ctx = c.getContext('2d');
        ctx.clearRect(0, 0, c.width, c.height);

        const colors = ['#ef4444', '#f59e0b', '#10b981', '#a78bfa'];
        const maxLen = Math.max(...results.map(r => r.speedProfile.length));

        // Axes
        ctx.strokeStyle = '#1e293b';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(40, 10);
        ctx.lineTo(40, c.height - 30);
        ctx.lineTo(c.width - 10, c.height - 30);
        ctx.stroke();

        // Y labels
        ctx.fillStyle = '#64748b';
        ctx.font = '9px "JetBrains Mono", monospace';
        ctx.textAlign = 'right';
        for (let v = 0; v <= 15; v += 5) {
            const y = c.height - 30 - (v / 15) * (c.height - 50);
            ctx.fillText(`${v}`, 35, y + 3);
        }

        for (let i = 0; i < results.length; i++) {
            const prof = results[i].speedProfile;
            ctx.strokeStyle = colors[i];
            ctx.lineWidth = 1.5;
            ctx.beginPath();
            for (let j = 0; j < prof.length; j++) {
                const x = 40 + (j / maxLen) * (c.width - 60);
                const y = c.height - 30 - (prof[j] / 15) * (c.height - 50);
                if (j === 0) ctx.moveTo(x, y);
                else ctx.lineTo(x, y);
            }
            ctx.stroke();
        }

        // Legend
        ctx.font = '9px "JetBrains Mono", monospace';
        for (let i = 0; i < results.length; i++) {
            const x = 50 + i * 85;
            ctx.fillStyle = colors[i];
            ctx.fillRect(x, 5, 10, 10);
            ctx.fillStyle = '#94a3b8';
            ctx.fillText(results[i].name, x + 14, 14);
        }
    }

    // === Systems tab: animate pipeline latencies ===
    function animatePipeline() {
        const stages = ['sensor', 'perception', 'planning', 'control', 'actuator'];
        const baseTimes = [0.8, 2.1, 1.4, 0.5, 0.2];

        setInterval(() => {
            let total = 0;
            stages.forEach((stage, i) => {
                const jitter = (Math.random() - 0.5) * baseTimes[i] * 0.3;
                const time = Math.max(0.1, baseTimes[i] + jitter);
                total += time;
                const el = document.getElementById('stage-' + stage);
                if (el) {
                    el.querySelector('.stage-time').textContent = time.toFixed(1) + ' ms';
                    const pct = (time / 5.0) * 100;
                    el.querySelector('.bar-fill').style.width = pct + '%';
                }
            });
            document.getElementById('pipeline-total-ms').textContent = total.toFixed(1);
            document.getElementById('pipeline-rate').textContent = Math.round(1000 / total);
        }, 500);
    }

    // Animate CPU/MEM in systems tab
    function animateProcessStats() {
        const processes = document.querySelectorAll('.process[data-detail]');
        setInterval(() => {
            processes.forEach(proc => {
                const cpuEl = proc.querySelector('.cpu-val');
                const memEl = proc.querySelector('.mem-val');
                if (cpuEl) {
                    const base = parseFloat(cpuEl.textContent);
                    const jitter = (Math.random() - 0.5) * base * 0.2;
                    cpuEl.textContent = Math.max(1, base + jitter).toFixed(0) + '%';
                }
                if (memEl) {
                    const base = parseFloat(memEl.textContent);
                    const jitter = (Math.random() - 0.5) * 0.3;
                    memEl.textContent = (base + jitter).toFixed(1) + ' MB';
                }
            });
        }, 1000);
    }

    // Start animations
    animatePipeline();
    animateProcessStats();

    // Initial render: show empty track
    const initSim = Sim.createSimulation(0, 0, 8.0, 0);
    Renderer.setCamera(0, 0, 2.5);
    Renderer.render(initSim, 'PID');
})();
