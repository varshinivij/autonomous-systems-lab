// renderer.js - Canvas rendering for the racing simulation

const Renderer = (() => {
    let canvas, ctx;
    let camera = { x: 0, y: 0, zoom: 2.5 };
    let trail = [];
    const MAX_TRAIL = 800;
    let particles = [];
    let frameCount = 0;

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
        // Dark background with subtle radial gradient
        const grd = ctx.createRadialGradient(
            canvas.width / 2, canvas.height / 2, 0,
            canvas.width / 2, canvas.height / 2, canvas.width * 0.7
        );
        grd.addColorStop(0, '#0f1520');
        grd.addColorStop(1, '#060a10');
        ctx.fillStyle = grd;
        ctx.fillRect(0, 0, canvas.width, canvas.height);

        // Dot grid instead of line grid
        ctx.fillStyle = 'rgba(34, 211, 238, 0.04)';
        const gridSize = 20;
        const startX = Math.floor((camera.x - canvas.width / 2 / camera.zoom) / gridSize) * gridSize;
        const startY = Math.floor((camera.y - canvas.height / 2 / camera.zoom) / gridSize) * gridSize;
        const endX = camera.x + canvas.width / 2 / camera.zoom;
        const endY = camera.y + canvas.height / 2 / camera.zoom;

        for (let x = startX; x <= endX; x += gridSize) {
            for (let y = startY; y <= endY; y += gridSize) {
                const [sx, sy] = worldToScreen(x, y);
                ctx.beginPath();
                ctx.arc(sx, sy, 1, 0, 2 * Math.PI);
                ctx.fill();
            }
        }
    }

    function computeEdges(wp, trackWidth) {
        const leftEdge = [], rightEdge = [];
        for (let i = 0; i < wp.length; i++) {
            const prev = wp[(i - 1 + wp.length) % wp.length];
            const next = wp[(i + 1) % wp.length];
            const dir = { x: next.x - prev.x, y: next.y - prev.y };
            const len = Math.sqrt(dir.x * dir.x + dir.y * dir.y);
            if (len < 1e-9) continue;
            const nx = -dir.y / len, ny = dir.x / len;
            const hw = trackWidth / 2;
            leftEdge.push({ x: wp[i].x + nx * hw, y: wp[i].y + ny * hw });
            rightEdge.push({ x: wp[i].x - nx * hw, y: wp[i].y - ny * hw });
        }
        return { leftEdge, rightEdge };
    }

    function drawTrack(track) {
        const wp = track.waypoints;
        if (wp.length < 2) return;

        const { leftEdge, rightEdge } = computeEdges(wp, track.trackWidth);

        // === Track surface as filled polygon ===
        ctx.save();
        ctx.beginPath();
        if (leftEdge.length > 0) {
            const [sx, sy] = worldToScreen(leftEdge[0].x, leftEdge[0].y);
            ctx.moveTo(sx, sy);
            for (let i = 1; i < leftEdge.length; i++) {
                const [ex, ey] = worldToScreen(leftEdge[i].x, leftEdge[i].y);
                ctx.lineTo(ex, ey);
            }
        }
        // Go back along right edge in reverse
        if (rightEdge.length > 0) {
            for (let i = rightEdge.length - 1; i >= 0; i--) {
                const [ex, ey] = worldToScreen(rightEdge[i].x, rightEdge[i].y);
                ctx.lineTo(ex, ey);
            }
        }
        ctx.closePath();

        // Asphalt gradient
        const grd = ctx.createLinearGradient(0, 0, canvas.width, canvas.height);
        grd.addColorStop(0, '#1a1f2e');
        grd.addColorStop(0.5, '#161b28');
        grd.addColorStop(1, '#1a1f2e');
        ctx.fillStyle = grd;
        ctx.fill();
        ctx.restore();

        // === Racing line (center) ===
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.06)';
        ctx.lineWidth = 1;
        ctx.setLineDash([8, 12]);
        ctx.beginPath();
        const [cx0, cy0] = worldToScreen(wp[0].x, wp[0].y);
        ctx.moveTo(cx0, cy0);
        for (let i = 1; i <= wp.length; i++) {
            const p = wp[i % wp.length];
            const [sx, sy] = worldToScreen(p.x, p.y);
            ctx.lineTo(sx, sy);
        }
        ctx.closePath();
        ctx.stroke();
        ctx.setLineDash([]);

        // === Curb stripes (alternating red/white on edges) ===
        drawCurbStripes(leftEdge, 'outer');
        drawCurbStripes(rightEdge, 'inner');

        // === Edge glow lines ===
        for (const edge of [leftEdge, rightEdge]) {
            if (edge.length < 2) continue;

            // Outer glow
            ctx.strokeStyle = 'rgba(34, 211, 238, 0.12)';
            ctx.lineWidth = 4;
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

            // Sharp edge
            ctx.strokeStyle = 'rgba(34, 211, 238, 0.35)';
            ctx.lineWidth = 1.5;
            ctx.beginPath();
            const [sx2, sy2] = worldToScreen(edge[0].x, edge[0].y);
            ctx.moveTo(sx2, sy2);
            for (let i = 1; i <= edge.length; i++) {
                const p = edge[i % edge.length];
                const [ex, ey] = worldToScreen(p.x, p.y);
                ctx.lineTo(ex, ey);
            }
            ctx.closePath();
            ctx.stroke();
        }

        // === Start/finish checkerboard ===
        drawFinishLine(wp, track.trackWidth);

        // === Waypoint dots (subtle) ===
        ctx.fillStyle = 'rgba(245, 158, 11, 0.12)';
        for (let i = 0; i < wp.length; i += 8) {
            const [wx, wy] = worldToScreen(wp[i].x, wp[i].y);
            ctx.beginPath();
            ctx.arc(wx, wy, 1.5, 0, 2 * Math.PI);
            ctx.fill();
        }
    }

    function drawCurbStripes(edge, side) {
        if (edge.length < 2) return;
        const stripeLen = 6; // segments per stripe
        const colors = ['#ef4444', '#e2e8f0'];

        for (let i = 0; i < edge.length; i += stripeLen) {
            const colorIdx = Math.floor(i / stripeLen) % 2;
            ctx.strokeStyle = colors[colorIdx];
            ctx.globalAlpha = 0.25;
            ctx.lineWidth = 3 * camera.zoom / 2.5;
            ctx.beginPath();
            const startIdx = i;
            const endIdx = Math.min(i + stripeLen, edge.length);
            const [sx, sy] = worldToScreen(edge[startIdx].x, edge[startIdx].y);
            ctx.moveTo(sx, sy);
            for (let j = startIdx + 1; j < endIdx; j++) {
                const [ex, ey] = worldToScreen(edge[j].x, edge[j].y);
                ctx.lineTo(ex, ey);
            }
            ctx.stroke();
        }
        ctx.globalAlpha = 1.0;
    }

    function drawFinishLine(wp, trackWidth) {
        if (wp.length < 2) return;
        const p0 = wp[0], p1 = wp[1];
        const dir = { x: p1.x - p0.x, y: p1.y - p0.y };
        const len = Math.sqrt(dir.x * dir.x + dir.y * dir.y);
        if (len < 1e-9) return;
        const nx = -dir.y / len, ny = dir.x / len;
        const hw = trackWidth / 2;

        // Draw checkerboard pattern across the finish
        const numSquares = 6;
        const squareSize = trackWidth / numSquares;

        for (let row = 0; row < 2; row++) {
            for (let col = 0; col < numSquares; col++) {
                const isWhite = (row + col) % 2 === 0;
                const offset = -hw + col * squareSize;
                const cx = p0.x + nx * (offset + squareSize / 2) + (dir.x / len) * (row * squareSize / 2 - squareSize / 4);
                const cy = p0.y + ny * (offset + squareSize / 2) + (dir.y / len) * (row * squareSize / 2 - squareSize / 4);

                const [sx, sy] = worldToScreen(cx, cy);
                const size = squareSize * camera.zoom * 0.45;

                ctx.fillStyle = isWhite ? 'rgba(255,255,255,0.7)' : 'rgba(0,0,0,0.7)';
                ctx.fillRect(sx - size / 2, sy - size / 2, size, size);
            }
        }
    }

    function drawTrail() {
        if (trail.length < 2) return;

        // Glowing trail with width variation
        for (let i = 1; i < trail.length; i++) {
            const t = i / trail.length;
            const [x1, y1] = worldToScreen(trail[i - 1].x, trail[i - 1].y);
            const [x2, y2] = worldToScreen(trail[i].x, trail[i].y);

            // Outer glow
            ctx.strokeStyle = `rgba(16, 185, 129, ${t * 0.15})`;
            ctx.lineWidth = 6 * t;
            ctx.beginPath();
            ctx.moveTo(x1, y1);
            ctx.lineTo(x2, y2);
            ctx.stroke();

            // Core line
            ctx.strokeStyle = `rgba(52, 211, 153, ${0.2 + t * 0.6})`;
            ctx.lineWidth = 2 * t + 0.5;
            ctx.beginPath();
            ctx.moveTo(x1, y1);
            ctx.lineTo(x2, y2);
            ctx.stroke();
        }
    }

    function spawnParticles(pos, heading, speed) {
        if (speed < 2 || frameCount % 2 !== 0) return;
        const angle = heading + Math.PI + (Math.random() - 0.5) * 0.8;
        particles.push({
            x: pos.x, y: pos.y,
            vx: Math.cos(angle) * speed * 0.3 * Math.random(),
            vy: Math.sin(angle) * speed * 0.3 * Math.random(),
            life: 1.0,
            decay: 0.02 + Math.random() * 0.03,
            size: 1 + Math.random() * 2
        });
    }

    function updateAndDrawParticles() {
        ctx.save();
        for (let i = particles.length - 1; i >= 0; i--) {
            const p = particles[i];
            p.x += p.vx * 0.016;
            p.y += p.vy * 0.016;
            p.life -= p.decay;
            if (p.life <= 0) { particles.splice(i, 1); continue; }

            const [sx, sy] = worldToScreen(p.x, p.y);
            const alpha = p.life * 0.6;
            ctx.fillStyle = `rgba(34, 211, 238, ${alpha})`;
            ctx.beginPath();
            ctx.arc(sx, sy, p.size * p.life, 0, 2 * Math.PI);
            ctx.fill();
        }
        ctx.restore();
        // Cap particles
        if (particles.length > 200) particles.splice(0, particles.length - 200);
    }

    function drawVehicle(vehicle) {
        const [sx, sy] = worldToScreen(vehicle.pos.x, vehicle.pos.y);
        const scale = camera.zoom;
        const len = 4.5 * scale;
        const wid = 2.2 * scale;

        ctx.save();
        ctx.translate(sx, sy);
        ctx.rotate(-vehicle.heading);

        // Headlight beams
        ctx.save();
        const beamGrd = ctx.createRadialGradient(len * 1.2, 0, 0, len * 1.2, 0, len * 4);
        beamGrd.addColorStop(0, 'rgba(255, 255, 220, 0.12)');
        beamGrd.addColorStop(1, 'rgba(255, 255, 220, 0)');
        ctx.fillStyle = beamGrd;
        ctx.beginPath();
        ctx.moveTo(len, -wid * 0.3);
        ctx.lineTo(len * 5, -wid * 2);
        ctx.lineTo(len * 5, wid * 2);
        ctx.lineTo(len, wid * 0.3);
        ctx.closePath();
        ctx.fill();
        ctx.restore();

        // Car shadow
        ctx.fillStyle = 'rgba(0, 0, 0, 0.3)';
        ctx.beginPath();
        ctx.ellipse(2, 2, len * 0.9, wid * 0.8, 0, 0, 2 * Math.PI);
        ctx.fill();

        // Car body - main shape
        ctx.fillStyle = '#0ea5e9';
        ctx.shadowColor = '#22d3ee';
        ctx.shadowBlur = 20;
        ctx.beginPath();
        ctx.moveTo(len, 0);
        ctx.quadraticCurveTo(len * 0.8, -wid * 0.8, -len * 0.3, -wid);
        ctx.lineTo(-len * 0.6, -wid * 0.8);
        ctx.quadraticCurveTo(-len * 0.7, 0, -len * 0.6, wid * 0.8);
        ctx.lineTo(-len * 0.3, wid);
        ctx.quadraticCurveTo(len * 0.8, wid * 0.8, len, 0);
        ctx.closePath();
        ctx.fill();
        ctx.shadowBlur = 0;

        // Windshield
        ctx.fillStyle = 'rgba(34, 211, 238, 0.4)';
        ctx.beginPath();
        ctx.moveTo(len * 0.5, -wid * 0.4);
        ctx.lineTo(len * 0.1, -wid * 0.6);
        ctx.lineTo(len * 0.1, wid * 0.6);
        ctx.lineTo(len * 0.5, wid * 0.4);
        ctx.closePath();
        ctx.fill();

        // Rear wing
        ctx.fillStyle = '#164e63';
        ctx.fillRect(-len * 0.65, -wid * 1.1, len * 0.1, wid * 2.2);

        // Front wheels (turned by steering)
        for (const side of [-1, 1]) {
            ctx.save();
            ctx.translate(len * 0.4, side * wid * 0.9);
            ctx.rotate(-vehicle.steering);
            ctx.fillStyle = '#1e293b';
            ctx.fillRect(-3 * scale / 2.5, -1.5 * scale / 2.5, 6 * scale / 2.5, 3 * scale / 2.5);
            ctx.restore();
        }

        // Rear wheels
        for (const side of [-1, 1]) {
            ctx.fillStyle = '#1e293b';
            ctx.fillRect(-len * 0.5 - 2, side * wid * 0.9 - 1.5 * scale / 2.5, 6 * scale / 2.5, 3 * scale / 2.5);
        }

        // Taillights
        ctx.fillStyle = '#ef4444';
        ctx.shadowColor = '#ef4444';
        ctx.shadowBlur = 8;
        ctx.fillRect(-len * 0.6, -wid * 0.7, 2, wid * 0.25);
        ctx.fillRect(-len * 0.6, wid * 0.45, 2, wid * 0.25);
        ctx.shadowBlur = 0;

        // Headlights
        ctx.fillStyle = '#fef9c3';
        ctx.shadowColor = '#fef9c3';
        ctx.shadowBlur = 6;
        ctx.beginPath();
        ctx.arc(len * 0.85, -wid * 0.3, 1.5, 0, 2 * Math.PI);
        ctx.fill();
        ctx.beginPath();
        ctx.arc(len * 0.85, wid * 0.3, 1.5, 0, 2 * Math.PI);
        ctx.fill();
        ctx.shadowBlur = 0;

        ctx.restore();

        // Spawn exhaust particles
        spawnParticles(vehicle.pos, vehicle.heading, vehicle.speed);
    }

    function drawMPCPrediction(controller) {
        if (!controller.predictedPath || controller.predictedPath.length < 2) return;
        const path = controller.predictedPath;

        // Prediction glow
        for (let i = 1; i < path.length; i++) {
            const t = 1 - i / path.length;
            const [x1, y1] = worldToScreen(path[i - 1].x, path[i - 1].y);
            const [x2, y2] = worldToScreen(path[i].x, path[i].y);

            ctx.strokeStyle = `rgba(167, 139, 250, ${t * 0.4})`;
            ctx.lineWidth = 3 * t;
            ctx.beginPath();
            ctx.moveTo(x1, y1);
            ctx.lineTo(x2, y2);
            ctx.stroke();
        }

        // Dots at prediction points
        for (let i = 0; i < path.length; i += 3) {
            const t = 1 - i / path.length;
            const [px, py] = worldToScreen(path[i].x, path[i].y);
            ctx.fillStyle = `rgba(167, 139, 250, ${t * 0.5})`;
            ctx.beginPath();
            ctx.arc(px, py, 2 * t, 0, 2 * Math.PI);
            ctx.fill();
        }
    }

    function drawHUD(telemetry, algoName) {
        const pad = 12;

        // Background panel
        ctx.fillStyle = 'rgba(10, 14, 23, 0.85)';
        ctx.beginPath();
        ctx.roundRect(pad, pad, 180, 80, 6);
        ctx.fill();
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.3)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(pad, pad, 180, 80, 6);
        ctx.stroke();

        // Algorithm name
        ctx.fillStyle = '#22d3ee';
        ctx.font = 'bold 13px "JetBrains Mono", monospace';
        ctx.fillText(algoName.toUpperCase(), pad + 10, pad + 20);

        // Speed
        ctx.fillStyle = '#94a3b8';
        ctx.font = '9px "JetBrains Mono", monospace';
        ctx.fillText('SPEED', pad + 10, pad + 38);
        ctx.fillStyle = '#e2e8f0';
        ctx.font = 'bold 16px "JetBrains Mono", monospace';
        ctx.fillText(`${telemetry.velocity.toFixed(1)}`, pad + 10, pad + 56);
        ctx.fillStyle = '#64748b';
        ctx.font = '9px "JetBrains Mono", monospace';
        ctx.fillText('m/s', pad + 60, pad + 56);

        // Lap time
        ctx.fillStyle = '#94a3b8';
        ctx.font = '9px "JetBrains Mono", monospace';
        ctx.fillText('LAP', pad + 100, pad + 38);
        ctx.fillStyle = '#e2e8f0';
        ctx.font = 'bold 16px "JetBrains Mono", monospace';
        ctx.fillText(`${telemetry.lapTime.toFixed(1)}s`, pad + 100, pad + 56);

        // Speed bar
        const barX = pad + 10, barY = pad + 65, barW = 160, barH = 4;
        ctx.fillStyle = '#1e293b';
        ctx.beginPath();
        ctx.roundRect(barX, barY, barW, barH, 2);
        ctx.fill();
        const speedPct = Math.min(1, telemetry.velocity / 15.0);
        const barGrd = ctx.createLinearGradient(barX, 0, barX + barW * speedPct, 0);
        barGrd.addColorStop(0, '#10b981');
        barGrd.addColorStop(1, '#22d3ee');
        ctx.fillStyle = barGrd;
        ctx.beginPath();
        ctx.roundRect(barX, barY, barW * speedPct, barH, 2);
        ctx.fill();
    }

    function addTrailPoint(pos) {
        trail.push({ ...pos });
        if (trail.length > MAX_TRAIL) trail.shift();
    }

    function resetTrail() {
        trail = [];
        particles = [];
    }

    function setCamera(x, y, zoom) {
        camera.x = x;
        camera.y = y;
        if (zoom !== undefined) camera.zoom = zoom;
    }

    function render(sim, algoName) {
        frameCount++;
        clear();
        drawTrack(sim.track);
        drawTrail();
        updateAndDrawParticles();
        if (sim.controller && sim.controller.predictedPath) {
            drawMPCPrediction(sim.controller);
        }
        drawVehicle(sim.vehicle);
        const lastSnap = sim.history[sim.history.length - 1];
        if (lastSnap) {
            drawHUD(lastSnap.telemetry, algoName);
        }
    }

    return { init, render, addTrailPoint, resetTrail, setCamera, resize, _camX: 0, _camY: 0 };
})();
