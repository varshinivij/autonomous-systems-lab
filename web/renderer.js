// renderer.js - Canvas rendering for the racing simulation

const Renderer = (() => {
    let canvas, ctx;
    let camera = { x: 0, y: 0, zoom: 2.5 };
    let trail = [];
    const MAX_TRAIL = 500;

    function init(canvasEl) {
        canvas = canvasEl;
        ctx = canvas.getContext('2d');
        resize();
        window.addEventListener('resize', resize);
    }

    function resize() {
        const rect = canvas.parentElement.getBoundingClientRect();
        canvas.width = rect.width - 32;
        canvas.height = Math.max(500, rect.height - 60);
    }

    function worldToScreen(wx, wy) {
        const sx = (wx - camera.x) * camera.zoom + canvas.width / 2;
        const sy = -(wy - camera.y) * camera.zoom + canvas.height / 2;
        return [sx, sy];
    }

    function clear() {
        ctx.fillStyle = '#0a0e17';
        ctx.fillRect(0, 0, canvas.width, canvas.height);

        // Grid
        ctx.strokeStyle = '#111827';
        ctx.lineWidth = 1;
        const gridSize = 20;
        const startX = Math.floor((camera.x - canvas.width / 2 / camera.zoom) / gridSize) * gridSize;
        const startY = Math.floor((camera.y - canvas.height / 2 / camera.zoom) / gridSize) * gridSize;
        const endX = camera.x + canvas.width / 2 / camera.zoom;
        const endY = camera.y + canvas.height / 2 / camera.zoom;

        for (let x = startX; x <= endX; x += gridSize) {
            const [sx] = worldToScreen(x, 0);
            ctx.beginPath();
            ctx.moveTo(sx, 0);
            ctx.lineTo(sx, canvas.height);
            ctx.stroke();
        }
        for (let y = startY; y <= endY; y += gridSize) {
            const [, sy] = worldToScreen(0, y);
            ctx.beginPath();
            ctx.moveTo(0, sy);
            ctx.lineTo(canvas.width, sy);
            ctx.stroke();
        }
    }

    function drawTrack(track) {
        const wp = track.waypoints;
        if (wp.length < 2) return;

        // Track surface (wide path)
        ctx.strokeStyle = '#1e293b';
        ctx.lineWidth = track.trackWidth * camera.zoom;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.beginPath();
        const [sx0, sy0] = worldToScreen(wp[0].x, wp[0].y);
        ctx.moveTo(sx0, sy0);
        for (let i = 1; i <= wp.length; i++) {
            const p = wp[i % wp.length];
            const [sx, sy] = worldToScreen(p.x, p.y);
            ctx.lineTo(sx, sy);
        }
        ctx.closePath();
        ctx.stroke();

        // Track edges
        ctx.strokeStyle = '#334155';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 5]);
        // Compute edges using normals
        const leftEdge = [], rightEdge = [];
        for (let i = 0; i < wp.length; i++) {
            const prev = wp[(i - 1 + wp.length) % wp.length];
            const next = wp[(i + 1) % wp.length];
            const dir = { x: next.x - prev.x, y: next.y - prev.y };
            const len = Math.sqrt(dir.x * dir.x + dir.y * dir.y);
            if (len < 1e-9) continue;
            const nx = -dir.y / len, ny = dir.x / len;
            const hw = track.trackWidth / 2;
            leftEdge.push({ x: wp[i].x + nx * hw, y: wp[i].y + ny * hw });
            rightEdge.push({ x: wp[i].x - nx * hw, y: wp[i].y - ny * hw });
        }

        for (const edge of [leftEdge, rightEdge]) {
            if (edge.length < 2) continue;
            ctx.beginPath();
            const [sx, sy] = worldToScreen(edge[0].x, edge[0].y);
            ctx.moveTo(sx, sy);
            for (let i = 1; i <= edge.length; i++) {
                const p = edge[i % edge.length];
                const [ex, ey] = worldToScreen(p.x, p.y);
                ctx.lineTo(ex, ey);
            }
            ctx.closePath();
            ctx.stroke();
        }
        ctx.setLineDash([]);

        // Start/finish line
        const [fsx, fsy] = worldToScreen(wp[0].x, wp[0].y);
        ctx.fillStyle = '#f59e0b';
        ctx.fillRect(fsx - 3, fsy - 3, 6, 6);

        // Waypoint dots (sparse)
        ctx.fillStyle = 'rgba(245, 158, 11, 0.2)';
        for (let i = 0; i < wp.length; i += 5) {
            const [wx, wy] = worldToScreen(wp[i].x, wp[i].y);
            ctx.beginPath();
            ctx.arc(wx, wy, 2, 0, 2 * Math.PI);
            ctx.fill();
        }
    }

    function drawTrail() {
        if (trail.length < 2) return;
        for (let i = 1; i < trail.length; i++) {
            const alpha = 0.1 + 0.5 * (i / trail.length);
            ctx.strokeStyle = `rgba(16, 185, 129, ${alpha})`;
            ctx.lineWidth = 2;
            ctx.beginPath();
            const [x1, y1] = worldToScreen(trail[i - 1].x, trail[i - 1].y);
            const [x2, y2] = worldToScreen(trail[i].x, trail[i].y);
            ctx.moveTo(x1, y1);
            ctx.lineTo(x2, y2);
            ctx.stroke();
        }
    }

    function drawVehicle(vehicle) {
        const [sx, sy] = worldToScreen(vehicle.pos.x, vehicle.pos.y);
        const len = 4 * camera.zoom;
        const wid = 2 * camera.zoom;

        ctx.save();
        ctx.translate(sx, sy);
        ctx.rotate(-vehicle.heading);

        // Car body
        ctx.fillStyle = '#22d3ee';
        ctx.shadowColor = '#22d3ee';
        ctx.shadowBlur = 12;
        ctx.beginPath();
        ctx.moveTo(len, 0);
        ctx.lineTo(-len * 0.6, -wid);
        ctx.lineTo(-len * 0.4, 0);
        ctx.lineTo(-len * 0.6, wid);
        ctx.closePath();
        ctx.fill();
        ctx.shadowBlur = 0;

        // Steering indicator
        ctx.save();
        ctx.translate(len * 0.5, 0);
        ctx.rotate(-vehicle.steering * 2);
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(0, -wid * 0.6);
        ctx.lineTo(0, wid * 0.6);
        ctx.stroke();
        ctx.restore();

        ctx.restore();
    }

    function drawMPCPrediction(controller) {
        if (!controller.predictedPath || controller.predictedPath.length < 2) return;
        const path = controller.predictedPath;
        ctx.strokeStyle = 'rgba(167, 139, 250, 0.5)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        const [sx, sy] = worldToScreen(path[0].x, path[0].y);
        ctx.moveTo(sx, sy);
        for (let i = 1; i < path.length; i++) {
            const [px, py] = worldToScreen(path[i].x, path[i].y);
            ctx.lineTo(px, py);
        }
        ctx.stroke();
        ctx.setLineDash([]);
    }

    function drawHUD(telemetry, algoName) {
        // Algorithm name badge
        ctx.fillStyle = 'rgba(10, 14, 23, 0.8)';
        ctx.fillRect(10, 10, 160, 32);
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 1;
        ctx.strokeRect(10, 10, 160, 32);
        ctx.fillStyle = '#22d3ee';
        ctx.font = '14px "JetBrains Mono", monospace';
        ctx.fillText(algoName.toUpperCase(), 20, 31);

        // Speed bar
        const speedPct = (telemetry.velocity / 15.0);
        ctx.fillStyle = 'rgba(10, 14, 23, 0.8)';
        ctx.fillRect(10, 50, 160, 20);
        ctx.fillStyle = '#10b981';
        ctx.fillRect(12, 52, 156 * speedPct, 16);
        ctx.fillStyle = '#e2e8f0';
        ctx.font = '10px "JetBrains Mono", monospace';
        ctx.fillText(`SPEED: ${telemetry.velocity.toFixed(1)} m/s`, 16, 64);
    }

    function addTrailPoint(pos) {
        trail.push({ ...pos });
        if (trail.length > MAX_TRAIL) trail.shift();
    }

    function resetTrail() {
        trail = [];
    }

    function setCamera(x, y, zoom) {
        camera.x = x;
        camera.y = y;
        if (zoom !== undefined) camera.zoom = zoom;
    }

    function render(sim, algoName) {
        clear();
        drawTrack(sim.track);
        drawTrail();
        if (sim.controller && sim.controller.predictedPath) {
            drawMPCPrediction(sim.controller);
        }
        drawVehicle(sim.vehicle);
        const lastSnap = sim.history[sim.history.length - 1];
        if (lastSnap) {
            drawHUD(lastSnap.telemetry, algoName);
        }
    }

    return { init, render, addTrailPoint, resetTrail, setCamera, resize };
})();
