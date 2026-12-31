// renderer.js - Canvas rendering for the racing simulation

const Renderer = (() => {
    let canvas, ctx;
    let camera = { x: 0, y: 0, zoom: 2.5, targetZoom: 2.5 };
    let trail = [];
    const MAX_TRAIL = 1200;
    let particles = [];
    let frameCount = 0;
    let lastSteer = 0;
    let screenShake = { x: 0, y: 0 };
    // Cache edges per track object
    let cachedTrack = null;
    let cachedEdges = null;

    function init(canvasEl) {
        canvas = canvasEl;
        ctx = canvas.getContext('2d');
        resize();
        window.addEventListener('resize', resize);
    }

    function resize() {
        const rect = canvas.parentElement.getBoundingClientRect();
        canvas.width = rect.width - 32;
        canvas.height = Math.max(520, rect.height - 60);
    }

    function worldToScreen(wx, wy) {
        const sx = (wx - camera.x) * camera.zoom + canvas.width / 2 + screenShake.x;
        const sy = -(wy - camera.y) * camera.zoom + canvas.height / 2 + screenShake.y;
        return [sx, sy];
    }

    // === Background ===
    function clear() {
        // Deep space background
        ctx.fillStyle = '#050a12';
        ctx.fillRect(0, 0, canvas.width, canvas.height);

        // Faint radial glow at center of view
        const grd = ctx.createRadialGradient(
            canvas.width / 2 + screenShake.x, canvas.height / 2 + screenShake.y,
            0, canvas.width / 2, canvas.height / 2, canvas.width * 0.6
        );
        grd.addColorStop(0, 'rgba(14, 116, 144, 0.04)');
        grd.addColorStop(1, 'rgba(0, 0, 0, 0)');
        ctx.fillStyle = grd;
        ctx.fillRect(0, 0, canvas.width, canvas.height);
    }

    function computeEdges(wp, trackWidth) {
        const leftEdge = [], rightEdge = [];
        for (let i = 0; i < wp.length; i++) {
            const prev = wp[(i - 1 + wp.length) % wp.length];
            const next = wp[(i + 1) % wp.length];
            const dx = next.x - prev.x, dy = next.y - prev.y;
            const len = Math.sqrt(dx * dx + dy * dy);
            if (len < 1e-9) { leftEdge.push(wp[i]); rightEdge.push(wp[i]); continue; }
            const nx = -dy / len, ny = dx / len;
            const hw = trackWidth / 2;
            leftEdge.push({ x: wp[i].x + nx * hw, y: wp[i].y + ny * hw });
            rightEdge.push({ x: wp[i].x - nx * hw, y: wp[i].y - ny * hw });
        }
        return { leftEdge, rightEdge };
    }

    function getEdges(track) {
        if (cachedTrack === track) return cachedEdges;
        cachedTrack = track;
        cachedEdges = computeEdges(track.waypoints, track.trackWidth);
        return cachedEdges;
    }

    // === TRACK DRAWING ===
    function drawTrack(track) {
        const wp = track.waypoints;
        if (wp.length < 2) return;
        const { leftEdge, rightEdge } = getEdges(track);

        // --- Green runoff / grass area ---
        drawRunoff(leftEdge, rightEdge, track.trackWidth);

        // --- Asphalt surface ---
        drawAsphalt(leftEdge, rightEdge);

        // --- Tire rubber marks (racing line) ---
        drawRubberLine(wp);

        // --- Center dashed line ---
        drawCenterLine(wp);

        // --- Kerb stripes (diagonal) ---
        drawKerbs(leftEdge, wp, track.trackWidth, 'left');
        drawKerbs(rightEdge, wp, track.trackWidth, 'right');

        // --- Edge barrier lines ---
        drawBarrierLines(leftEdge, rightEdge);

        // --- Finish line ---
        drawFinishLine(wp, leftEdge, rightEdge, track.trackWidth);
    }

    function drawRunoff(leftEdge, rightEdge, trackWidth) {
        // Wider runoff area behind the track
        const runoffScale = 1.6;
        const wp = cachedTrack.waypoints;

        // Create a wider polygon
        const outerLeft = [], outerRight = [];
        for (let i = 0; i < wp.length; i++) {
            const prev = wp[(i - 1 + wp.length) % wp.length];
            const next = wp[(i + 1) % wp.length];
            const dx = next.x - prev.x, dy = next.y - prev.y;
            const len = Math.sqrt(dx * dx + dy * dy);
            if (len < 1e-9) continue;
            const nx = -dy / len, ny = dx / len;
            const hw = trackWidth * runoffScale / 2;
            outerLeft.push({ x: wp[i].x + nx * hw, y: wp[i].y + ny * hw });
            outerRight.push({ x: wp[i].x - nx * hw, y: wp[i].y - ny * hw });
        }

        // Fill the runoff as the area between outer and inner edges
        // Just draw the outer polygon with green
        ctx.save();
        ctx.beginPath();
        for (let i = 0; i < outerLeft.length; i++) {
            const [sx, sy] = worldToScreen(outerLeft[i].x, outerLeft[i].y);
            i === 0 ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
        }
        for (let i = outerRight.length - 1; i >= 0; i--) {
            const [sx, sy] = worldToScreen(outerRight[i].x, outerRight[i].y);
            ctx.lineTo(sx, sy);
        }
        ctx.closePath();
        ctx.fillStyle = '#0a1a0f';
        ctx.fill();

        // Grass texture dots
        ctx.fillStyle = 'rgba(16, 80, 40, 0.15)';
        for (let i = 0; i < outerLeft.length; i += 3) {
            const [sx, sy] = worldToScreen(outerLeft[i].x, outerLeft[i].y);
            ctx.beginPath();
            ctx.arc(sx, sy, 1.5, 0, Math.PI * 2);
            ctx.fill();
            const [sx2, sy2] = worldToScreen(outerRight[i].x, outerRight[i].y);
            ctx.beginPath();
            ctx.arc(sx2, sy2, 1.5, 0, Math.PI * 2);
            ctx.fill();
        }
        ctx.restore();
    }

    function drawAsphalt(leftEdge, rightEdge) {
        ctx.save();
        ctx.beginPath();
        for (let i = 0; i < leftEdge.length; i++) {
            const [sx, sy] = worldToScreen(leftEdge[i].x, leftEdge[i].y);
            i === 0 ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
        }
        for (let i = rightEdge.length - 1; i >= 0; i--) {
            const [sx, sy] = worldToScreen(rightEdge[i].x, rightEdge[i].y);
            ctx.lineTo(sx, sy);
        }
        ctx.closePath();
        ctx.fillStyle = '#14181f';
        ctx.fill();

        // Subtle asphalt grain overlay
        ctx.clip();
        ctx.globalAlpha = 0.03;
        const step = 6;
        for (let sx = 0; sx < canvas.width; sx += step) {
            for (let sy = 0; sy < canvas.height; sy += step) {
                if (((sx * 7 + sy * 13) % 17) < 4) {
                    ctx.fillStyle = '#ffffff';
                    ctx.fillRect(sx, sy, 1, 1);
                }
            }
        }
        ctx.globalAlpha = 1;
        ctx.restore();
    }

    function drawRubberLine(wp) {
        // Dark rubber marks on the racing line
        ctx.strokeStyle = 'rgba(0, 0, 0, 0.25)';
        ctx.lineWidth = 4 * camera.zoom / 2.5;
        ctx.lineCap = 'round';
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
    }

    function drawCenterLine(wp) {
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([6 * camera.zoom / 2.5, 10 * camera.zoom / 2.5]);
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
        ctx.setLineDash([]);
    }

    function drawKerbs(edge, wp, trackWidth, side) {
        if (edge.length < 4) return;
        const kerbWidth = 2.5 * camera.zoom / 2.5;
        const stripeLen = 4;

        for (let i = 0; i < edge.length - 1; i += stripeLen) {
            const colorIdx = Math.floor(i / stripeLen) % 2;
            // Red and white diagonal kerbs
            const color1 = colorIdx === 0 ? 'rgba(220, 38, 38, 0.65)' : 'rgba(255, 255, 255, 0.55)';

            ctx.strokeStyle = color1;
            ctx.lineWidth = kerbWidth;
            ctx.lineCap = 'butt';
            ctx.beginPath();
            const end = Math.min(i + stripeLen, edge.length - 1);
            const [sx, sy] = worldToScreen(edge[i].x, edge[i].y);
            ctx.moveTo(sx, sy);
            for (let j = i + 1; j <= end; j++) {
                const [ex, ey] = worldToScreen(edge[j].x, edge[j].y);
                ctx.lineTo(ex, ey);
            }
            ctx.stroke();
        }
    }

    function drawBarrierLines(leftEdge, rightEdge) {
        for (const edge of [leftEdge, rightEdge]) {
            if (edge.length < 2) continue;

            // Wide outer glow
            ctx.strokeStyle = 'rgba(34, 211, 238, 0.07)';
            ctx.lineWidth = 6;
            ctx.beginPath();
            for (let i = 0; i <= edge.length; i++) {
                const p = edge[i % edge.length];
                const [sx, sy] = worldToScreen(p.x, p.y);
                i === 0 ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
            }
            ctx.closePath();
            ctx.stroke();

            // Mid glow
            ctx.strokeStyle = 'rgba(34, 211, 238, 0.18)';
            ctx.lineWidth = 2.5;
            ctx.beginPath();
            for (let i = 0; i <= edge.length; i++) {
                const p = edge[i % edge.length];
                const [sx, sy] = worldToScreen(p.x, p.y);
                i === 0 ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
            }
            ctx.closePath();
            ctx.stroke();

            // Crisp white edge
            ctx.strokeStyle = 'rgba(255, 255, 255, 0.5)';
            ctx.lineWidth = 1;
            ctx.beginPath();
            for (let i = 0; i <= edge.length; i++) {
                const p = edge[i % edge.length];
                const [sx, sy] = worldToScreen(p.x, p.y);
                i === 0 ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
            }
            ctx.closePath();
            ctx.stroke();
        }
    }

    function drawFinishLine(wp, leftEdge, rightEdge, trackWidth) {
        if (wp.length < 2 || leftEdge.length < 1 || rightEdge.length < 1) return;

        const lp = leftEdge[0], rp = rightEdge[0];
        const [lsx, lsy] = worldToScreen(lp.x, lp.y);
        const [rsx, rsy] = worldToScreen(rp.x, rp.y);

        // Direction along the finish line (left to right)
        const fdx = rsx - lsx, fdy = rsy - lsy;
        const fLen = Math.sqrt(fdx * fdx + fdy * fdy);
        if (fLen < 1) return;
        const fnx = fdx / fLen, fny = fdy / fLen;
        // Perpendicular (along track direction)
        const fpx = -fny, fpy = fnx;

        const numCols = 8;
        const numRows = 3;
        const cellW = fLen / numCols;
        const cellH = cellW * 0.6;

        for (let row = 0; row < numRows; row++) {
            for (let col = 0; col < numCols; col++) {
                const isWhite = (row + col) % 2 === 0;
                const cx = lsx + fnx * (col + 0.5) * cellW + fpx * (row - 1) * cellH;
                const cy = lsy + fny * (col + 0.5) * cellW + fpy * (row - 1) * cellH;

                ctx.fillStyle = isWhite ? 'rgba(255,255,255,0.75)' : 'rgba(0,0,0,0.75)';
                ctx.save();
                ctx.translate(cx, cy);
                ctx.fillRect(-cellW / 2, -cellH / 2, cellW, cellH);
                ctx.restore();
            }
        }
    }

    // === TRAIL ===
    function drawTrail() {
        if (trail.length < 3) return;

        // Single continuous path for performance, with graduated color
        const segments = 8;
        const segLen = Math.floor(trail.length / segments);

        for (let s = 0; s < segments; s++) {
            const startI = s * segLen;
            const endI = Math.min((s + 1) * segLen + 1, trail.length);
            const t = (s + 0.5) / segments;

            // Outer glow
            ctx.strokeStyle = `rgba(16, 185, 129, ${t * 0.12})`;
            ctx.lineWidth = 5 * t + 1;
            ctx.lineCap = 'round';
            ctx.lineJoin = 'round';
            ctx.beginPath();
            for (let i = startI; i < endI; i++) {
                const [sx, sy] = worldToScreen(trail[i].x, trail[i].y);
                i === startI ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
            }
            ctx.stroke();

            // Core
            ctx.strokeStyle = `rgba(52, 211, 153, ${0.15 + t * 0.55})`;
            ctx.lineWidth = 2 * t + 0.5;
            ctx.beginPath();
            for (let i = startI; i < endI; i++) {
                const [sx, sy] = worldToScreen(trail[i].x, trail[i].y);
                i === startI ? ctx.moveTo(sx, sy) : ctx.lineTo(sx, sy);
            }
            ctx.stroke();
        }

        // Bright tip
        if (trail.length > 1) {
            const tip = trail[trail.length - 1];
            const [tx, ty] = worldToScreen(tip.x, tip.y);
            ctx.fillStyle = 'rgba(52, 211, 153, 0.9)';
            ctx.shadowColor = '#34d399';
            ctx.shadowBlur = 10;
            ctx.beginPath();
            ctx.arc(tx, ty, 3, 0, Math.PI * 2);
            ctx.fill();
            ctx.shadowBlur = 0;
        }
    }

    // === PARTICLES ===
    function spawnParticles(vehicle) {
        const { pos, heading, speed, steering } = vehicle;
        const absSteer = Math.abs(steering);

        // Exhaust
        if (speed > 1 && frameCount % 3 === 0) {
            const a = heading + Math.PI + (Math.random() - 0.5) * 0.6;
            particles.push({
                x: pos.x - Math.cos(heading) * 3,
                y: pos.y - Math.sin(heading) * 3,
                vx: Math.cos(a) * speed * 0.2 * Math.random(),
                vy: Math.sin(a) * speed * 0.2 * Math.random(),
                life: 1.0, decay: 0.025 + Math.random() * 0.02,
                size: 1.5 + Math.random() * 1.5,
                type: 'exhaust'
            });
        }

        // Tire smoke when cornering hard
        if (absSteer > 0.2 && speed > 3 && frameCount % 2 === 0) {
            for (let i = 0; i < 2; i++) {
                const side = (Math.random() > 0.5 ? 1 : -1);
                const nx = -Math.sin(heading) * side * 2;
                const ny = Math.cos(heading) * side * 2;
                particles.push({
                    x: pos.x + nx - Math.cos(heading) * 2,
                    y: pos.y + ny - Math.sin(heading) * 2,
                    vx: (Math.random() - 0.5) * 2,
                    vy: (Math.random() - 0.5) * 2,
                    life: 1.0, decay: 0.015 + Math.random() * 0.015,
                    size: 2 + Math.random() * 3,
                    type: 'smoke'
                });
            }
        }

        // Sparks on very hard cornering at speed
        if (absSteer > 0.35 && speed > 6 && frameCount % 4 === 0) {
            for (let i = 0; i < 3; i++) {
                const a = heading + Math.PI + (Math.random() - 0.5) * 1.5;
                particles.push({
                    x: pos.x, y: pos.y,
                    vx: Math.cos(a) * (5 + Math.random() * 10),
                    vy: Math.sin(a) * (5 + Math.random() * 10),
                    life: 1.0, decay: 0.06 + Math.random() * 0.08,
                    size: 0.8 + Math.random() * 0.8,
                    type: 'spark'
                });
            }
        }
    }

    function updateAndDrawParticles() {
        for (let i = particles.length - 1; i >= 0; i--) {
            const p = particles[i];
            p.x += p.vx * 0.016;
            p.y += p.vy * 0.016;
            p.life -= p.decay;

            if (p.type === 'smoke') {
                p.size += 0.08; // smoke expands
                p.vx *= 0.96;
                p.vy *= 0.96;
            }
            if (p.type === 'spark') {
                p.vy -= 0.3; // gravity-ish
            }

            if (p.life <= 0) { particles.splice(i, 1); continue; }

            const [sx, sy] = worldToScreen(p.x, p.y);
            const alpha = p.life;

            if (p.type === 'exhaust') {
                ctx.fillStyle = `rgba(100, 150, 180, ${alpha * 0.3})`;
                ctx.beginPath();
                ctx.arc(sx, sy, p.size * p.life * camera.zoom / 2.5, 0, Math.PI * 2);
                ctx.fill();
            } else if (p.type === 'smoke') {
                ctx.fillStyle = `rgba(180, 180, 190, ${alpha * 0.15})`;
                ctx.beginPath();
                ctx.arc(sx, sy, p.size * camera.zoom / 2.5, 0, Math.PI * 2);
                ctx.fill();
            } else if (p.type === 'spark') {
                ctx.fillStyle = `rgba(255, ${180 + Math.random() * 75}, 50, ${alpha * 0.9})`;
                ctx.beginPath();
                ctx.arc(sx, sy, p.size * camera.zoom / 2.5, 0, Math.PI * 2);
                ctx.fill();
            }
        }
        if (particles.length > 400) particles.splice(0, particles.length - 400);
    }

    // === VEHICLE ===
    function drawVehicle(vehicle) {
        const [sx, sy] = worldToScreen(vehicle.pos.x, vehicle.pos.y);
        const z = camera.zoom;
        const L = 5 * z;   // length
        const W = 2.4 * z; // width

        // --- Light cast on track ---
        ctx.save();
        ctx.translate(sx, sy);
        ctx.rotate(-vehicle.heading);
        const lightGrd = ctx.createRadialGradient(L * 2, 0, 0, L * 2, 0, L * 6);
        lightGrd.addColorStop(0, 'rgba(255, 250, 220, 0.06)');
        lightGrd.addColorStop(0.5, 'rgba(255, 250, 220, 0.02)');
        lightGrd.addColorStop(1, 'rgba(0,0,0,0)');
        ctx.fillStyle = lightGrd;
        ctx.beginPath();
        ctx.arc(L * 2, 0, L * 6, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();

        ctx.save();
        ctx.translate(sx, sy);
        ctx.rotate(-vehicle.heading);

        // Shadow
        ctx.fillStyle = 'rgba(0,0,0,0.35)';
        ctx.beginPath();
        ctx.ellipse(1.5, 1.5, L * 0.85, W * 0.75, 0, 0, Math.PI * 2);
        ctx.fill();

        // === Car body (F1-style) ===
        // Main body
        const bodyGrd = ctx.createLinearGradient(-L * 0.6, -W, L, W);
        bodyGrd.addColorStop(0, '#075985');
        bodyGrd.addColorStop(0.4, '#0ea5e9');
        bodyGrd.addColorStop(0.6, '#38bdf8');
        bodyGrd.addColorStop(1, '#075985');
        ctx.fillStyle = bodyGrd;
        ctx.shadowColor = '#22d3ee';
        ctx.shadowBlur = 25;

        ctx.beginPath();
        // Nose cone
        ctx.moveTo(L * 1.05, 0);
        // Right side
        ctx.quadraticCurveTo(L * 0.85, -W * 0.35, L * 0.5, -W * 0.5);
        ctx.lineTo(L * 0.1, -W * 0.65);
        ctx.lineTo(-L * 0.15, -W * 0.85);
        // Sidepod bulge
        ctx.quadraticCurveTo(-L * 0.35, -W * 1.0, -L * 0.5, -W * 0.8);
        ctx.lineTo(-L * 0.6, -W * 0.5);
        // Rear
        ctx.quadraticCurveTo(-L * 0.65, 0, -L * 0.6, W * 0.5);
        // Left sidepod
        ctx.lineTo(-L * 0.5, W * 0.8);
        ctx.quadraticCurveTo(-L * 0.35, W * 1.0, -L * 0.15, W * 0.85);
        ctx.lineTo(L * 0.1, W * 0.65);
        ctx.lineTo(L * 0.5, W * 0.5);
        ctx.quadraticCurveTo(L * 0.85, W * 0.35, L * 1.05, 0);
        ctx.closePath();
        ctx.fill();
        ctx.shadowBlur = 0;

        // Body accent stripe
        ctx.strokeStyle = 'rgba(255,255,255,0.15)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(L * 0.9, 0);
        ctx.lineTo(-L * 0.5, 0);
        ctx.stroke();

        // Cockpit / windshield
        ctx.fillStyle = 'rgba(14, 165, 233, 0.5)';
        ctx.beginPath();
        ctx.moveTo(L * 0.4, -W * 0.25);
        ctx.quadraticCurveTo(L * 0.15, -W * 0.4, L * 0.0, -W * 0.35);
        ctx.lineTo(L * 0.0, W * 0.35);
        ctx.quadraticCurveTo(L * 0.15, W * 0.4, L * 0.4, W * 0.25);
        ctx.closePath();
        ctx.fill();
        // Cockpit highlight
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.4)';
        ctx.lineWidth = 0.5;
        ctx.stroke();

        // Front wing
        ctx.fillStyle = '#0c4a6e';
        ctx.fillRect(L * 0.75, -W * 0.95, L * 0.12, W * 1.9);
        // Front wing endplates
        ctx.fillStyle = '#0ea5e9';
        ctx.fillRect(L * 0.73, -W * 1.0, L * 0.16, W * 0.12);
        ctx.fillRect(L * 0.73, W * 0.88, L * 0.16, W * 0.12);

        // Rear wing
        ctx.fillStyle = '#0c4a6e';
        ctx.fillRect(-L * 0.68, -W * 1.15, L * 0.08, W * 2.3);
        // Rear wing DRS plate
        ctx.fillStyle = '#164e63';
        ctx.fillRect(-L * 0.73, -W * 1.1, L * 0.04, W * 2.2);

        // Wheels
        const wheelL = 3.2 * z / 2.5;
        const wheelW = 1.4 * z / 2.5;
        ctx.fillStyle = '#1a1a2e';
        ctx.strokeStyle = 'rgba(255,255,255,0.1)';
        ctx.lineWidth = 0.5;

        // Front wheels (steered)
        for (const side of [-1, 1]) {
            ctx.save();
            ctx.translate(L * 0.55, side * W * 0.95);
            ctx.rotate(-vehicle.steering);
            ctx.fillRect(-wheelL / 2, -wheelW / 2, wheelL, wheelW);
            ctx.strokeRect(-wheelL / 2, -wheelW / 2, wheelL, wheelW);
            // Tire mark
            ctx.fillStyle = 'rgba(100,100,100,0.3)';
            ctx.fillRect(-wheelL / 2 + 1, -wheelW / 2 + 1, wheelL - 2, wheelW - 2);
            ctx.fillStyle = '#1a1a2e';
            ctx.restore();
        }
        // Rear wheels
        for (const side of [-1, 1]) {
            ctx.fillRect(-L * 0.5 - wheelL / 2, side * W * 0.95 - wheelW / 2, wheelL, wheelW);
            ctx.strokeRect(-L * 0.5 - wheelL / 2, side * W * 0.95 - wheelW / 2, wheelL, wheelW);
        }

        // Headlights
        ctx.fillStyle = '#fef9c3';
        ctx.shadowColor = 'rgba(254, 249, 195, 0.8)';
        ctx.shadowBlur = 8;
        ctx.beginPath();
        ctx.arc(L * 0.92, -W * 0.2, 1.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.beginPath();
        ctx.arc(L * 0.92, W * 0.2, 1.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.shadowBlur = 0;

        // Taillights
        ctx.fillStyle = '#ef4444';
        ctx.shadowColor = '#ef4444';
        ctx.shadowBlur = 10;
        ctx.fillRect(-L * 0.62, -W * 0.65, 2.5, W * 0.3);
        ctx.fillRect(-L * 0.62, W * 0.35, 2.5, W * 0.3);
        // Taillight rain light center
        ctx.fillStyle = '#f87171';
        ctx.beginPath();
        ctx.arc(-L * 0.62, 0, 1.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.shadowBlur = 0;

        // Number/livery detail
        ctx.fillStyle = 'rgba(255,255,255,0.08)';
        ctx.font = `bold ${Math.max(6, 3 * z / 2.5)}px sans-serif`;
        ctx.textAlign = 'center';
        ctx.fillText('01', -L * 0.1, W * 0.12);

        ctx.restore();

        spawnParticles(vehicle);
    }

    // === MPC PREDICTION ===
    function drawMPCPrediction(controller) {
        if (!controller.predictedPath || controller.predictedPath.length < 2) return;
        const path = controller.predictedPath;

        // Ghost path
        ctx.lineWidth = 2;
        ctx.lineCap = 'round';
        for (let i = 1; i < path.length; i++) {
            const t = 1 - i / path.length;
            const [x1, y1] = worldToScreen(path[i - 1].x, path[i - 1].y);
            const [x2, y2] = worldToScreen(path[i].x, path[i].y);
            ctx.strokeStyle = `rgba(167, 139, 250, ${t * 0.35})`;
            ctx.lineWidth = 2.5 * t;
            ctx.beginPath();
            ctx.moveTo(x1, y1);
            ctx.lineTo(x2, y2);
            ctx.stroke();
        }

        // Dots
        for (let i = 0; i < path.length; i += 2) {
            const t = 1 - i / path.length;
            const [px, py] = worldToScreen(path[i].x, path[i].y);
            ctx.fillStyle = `rgba(167, 139, 250, ${t * 0.6})`;
            ctx.beginPath();
            ctx.arc(px, py, 2.5 * t, 0, Math.PI * 2);
            ctx.fill();
        }
    }

    // === HUD ===
    function drawHUD(telemetry, algoName) {
        const pad = 14;
        const w = 200, h = 90;

        // Frosted glass background
        ctx.fillStyle = 'rgba(5, 10, 18, 0.88)';
        ctx.beginPath();
        ctx.roundRect(pad, pad, w, h, 8);
        ctx.fill();
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.25)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(pad, pad, w, h, 8);
        ctx.stroke();

        // Accent bar at top
        const accentGrd = ctx.createLinearGradient(pad, 0, pad + w, 0);
        accentGrd.addColorStop(0, 'rgba(34, 211, 238, 0.6)');
        accentGrd.addColorStop(1, 'rgba(167, 139, 250, 0.3)');
        ctx.fillStyle = accentGrd;
        ctx.beginPath();
        ctx.roundRect(pad, pad, w, 2.5, [8, 8, 0, 0]);
        ctx.fill();

        // Algorithm name
        ctx.fillStyle = '#22d3ee';
        ctx.font = 'bold 12px "JetBrains Mono", monospace';
        ctx.textAlign = 'left';
        ctx.fillText(algoName.toUpperCase(), pad + 12, pad + 22);

        // Status indicator dot
        ctx.fillStyle = '#10b981';
        ctx.shadowColor = '#10b981';
        ctx.shadowBlur = 4;
        ctx.beginPath();
        ctx.arc(pad + w - 16, pad + 18, 3, 0, Math.PI * 2);
        ctx.fill();
        ctx.shadowBlur = 0;

        // Speed
        ctx.fillStyle = '#64748b';
        ctx.font = '8px "JetBrains Mono", monospace';
        ctx.fillText('SPEED', pad + 12, pad + 40);
        ctx.fillStyle = '#f1f5f9';
        ctx.font = 'bold 18px "JetBrains Mono", monospace';
        ctx.fillText(telemetry.velocity.toFixed(1), pad + 12, pad + 60);
        ctx.fillStyle = '#475569';
        ctx.font = '9px "JetBrains Mono", monospace';
        ctx.fillText('m/s', pad + 70, pad + 60);

        // Lap time
        ctx.fillStyle = '#64748b';
        ctx.font = '8px "JetBrains Mono", monospace';
        ctx.fillText('LAP', pad + 115, pad + 40);
        ctx.fillStyle = '#f1f5f9';
        ctx.font = 'bold 18px "JetBrains Mono", monospace';
        ctx.fillText(telemetry.lapTime.toFixed(1) + 's', pad + 115, pad + 60);

        // Speed bar
        const barX = pad + 12, barY = pad + 72, barW = w - 24, barH = 5;
        ctx.fillStyle = '#0f172a';
        ctx.beginPath();
        ctx.roundRect(barX, barY, barW, barH, 2.5);
        ctx.fill();

        const speedPct = Math.min(1, telemetry.velocity / 15.0);
        const barGrd = ctx.createLinearGradient(barX, 0, barX + barW * speedPct, 0);
        barGrd.addColorStop(0, '#10b981');
        barGrd.addColorStop(0.7, '#22d3ee');
        barGrd.addColorStop(1, '#a78bfa');
        ctx.fillStyle = barGrd;
        ctx.beginPath();
        ctx.roundRect(barX, barY, barW * speedPct, barH, 2.5);
        ctx.fill();
        // Bright tip on bar
        if (speedPct > 0.05) {
            ctx.fillStyle = 'rgba(255,255,255,0.7)';
            ctx.beginPath();
            ctx.arc(barX + barW * speedPct, barY + barH / 2, barH / 2, 0, Math.PI * 2);
            ctx.fill();
        }
    }

    // === MINIMAP ===
    function drawMinimap(track, vehicle) {
        const size = 110;
        const margin = 12;
        const mx = canvas.width - size - margin;
        const my = margin;

        // Background
        ctx.fillStyle = 'rgba(5, 10, 18, 0.85)';
        ctx.beginPath();
        ctx.roundRect(mx, my, size, size, 6);
        ctx.fill();
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.2)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(mx, my, size, size, 6);
        ctx.stroke();

        const wp = track.waypoints;
        if (wp.length < 2) return;

        // Compute bounds
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (const p of wp) {
            minX = Math.min(minX, p.x); maxX = Math.max(maxX, p.x);
            minY = Math.min(minY, p.y); maxY = Math.max(maxY, p.y);
        }
        const pad = 10;
        const rangeX = maxX - minX || 1, rangeY = maxY - minY || 1;
        const scale = (size - pad * 2) / Math.max(rangeX, rangeY);
        const offX = mx + pad + (size - pad * 2 - rangeX * scale) / 2;
        const offY = my + pad + (size - pad * 2 - rangeY * scale) / 2;

        const toMini = (p) => [
            offX + (p.x - minX) * scale,
            offY + (maxY - p.y) * scale  // flip y
        ];

        // Track outline
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.3)';
        ctx.lineWidth = 2;
        ctx.beginPath();
        const [sx0, sy0] = toMini(wp[0]);
        ctx.moveTo(sx0, sy0);
        for (let i = 1; i <= wp.length; i++) {
            const [sx, sy] = toMini(wp[i % wp.length]);
            ctx.lineTo(sx, sy);
        }
        ctx.closePath();
        ctx.stroke();

        // Trail on minimap
        ctx.strokeStyle = 'rgba(52, 211, 153, 0.4)';
        ctx.lineWidth = 1;
        if (trail.length > 2) {
            ctx.beginPath();
            const [tx0, ty0] = toMini(trail[0]);
            ctx.moveTo(tx0, ty0);
            for (let i = 1; i < trail.length; i += 4) {
                const [tx, ty] = toMini(trail[i]);
                ctx.lineTo(tx, ty);
            }
            ctx.stroke();
        }

        // Vehicle dot
        const [vx, vy] = toMini(vehicle.pos);
        ctx.fillStyle = '#22d3ee';
        ctx.shadowColor = '#22d3ee';
        ctx.shadowBlur = 6;
        ctx.beginPath();
        ctx.arc(vx, vy, 3, 0, Math.PI * 2);
        ctx.fill();
        ctx.shadowBlur = 0;

        // Label
        ctx.fillStyle = '#475569';
        ctx.font = '7px "JetBrains Mono", monospace';
        ctx.textAlign = 'right';
        ctx.fillText('MAP', mx + size - 6, my + size - 5);
        ctx.textAlign = 'left';
    }

    // === SCANLINE OVERLAY ===
    function drawScanlines() {
        ctx.globalAlpha = 0.02;
        ctx.fillStyle = '#000';
        for (let y = 0; y < canvas.height; y += 3) {
            ctx.fillRect(0, y, canvas.width, 1);
        }
        ctx.globalAlpha = 1;
    }

    // === PUBLIC API ===
    function addTrailPoint(pos) {
        trail.push({ ...pos });
        if (trail.length > MAX_TRAIL) trail.shift();
    }

    function resetTrail() {
        trail = [];
        particles = [];
        cachedTrack = null;
        cachedEdges = null;
    }

    function setCamera(x, y, zoom) {
        camera.x = x;
        camera.y = y;
        if (zoom !== undefined) camera.targetZoom = zoom;
        // Smooth zoom
        camera.zoom += (camera.targetZoom - camera.zoom) * 0.08;
    }

    function updateScreenShake(vehicle) {
        // Shake on hard cornering
        const steerDelta = Math.abs(vehicle.steering - lastSteer);
        lastSteer = vehicle.steering;
        const intensity = Math.min(3, steerDelta * vehicle.speed * 0.5);
        screenShake.x = (Math.random() - 0.5) * intensity;
        screenShake.y = (Math.random() - 0.5) * intensity;
    }

    function render(sim, algoName) {
        frameCount++;
        updateScreenShake(sim.vehicle);

        // Dynamic zoom: zoom out at high speed
        const speedZoomFactor = 1 - (sim.vehicle.speed / 30);
        const baseZoom = sim.track.trackWidth > 9 ? 2.8 : 2.5;
        camera.targetZoom = baseZoom * Math.max(0.75, speedZoomFactor);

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
        drawMinimap(sim.track, sim.vehicle);
        drawScanlines();
    }

    return { init, render, addTrailPoint, resetTrail, setCamera, resize, _camX: 0, _camY: 0 };
})();
