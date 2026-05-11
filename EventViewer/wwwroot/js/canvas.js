window.EventCanvas = (function () {
    // Colour helpers
    function hslToRgb(h, s, l) {
        h /= 360; s /= 100; l /= 100;
        let r, g, b;
        if (s === 0) { r = g = b = l; }
        else {
            const hue2rgb = (p, q, t) => {
                if (t < 0) t += 1;
                if (t > 1) t -= 1;
                if (t < 1 / 6) return p + (q - p) * 6 * t;
                if (t < 1 / 2) return q;
                if (t < 2 / 3) return p + (q - p) * (2 / 3 - t) * 6;
                return p;
            };
            const q = l < 0.5 ? l * (1 + s) : l + s - l * s;
            const p = 2 * l - q;
            r = hue2rgb(p, q, h + 1 / 3);
            g = hue2rgb(p, q, h);
            b = hue2rgb(p, q, h - 1 / 3);
        }
        return [Math.round(r * 255), Math.round(g * 255), Math.round(b * 255)];
    }

    function render(canvasId, points, pointSize, opacity, showGrid, colorByTime) {
        const canvas = document.getElementById(canvasId);
        if (!canvas) return;
        const ctx = canvas.getContext('2d');
        const W = canvas.width;
        const H = canvas.height;

        ctx.clearRect(0, 0, W, H);

        // Background
        ctx.fillStyle = '#080c12';
        ctx.fillRect(0, 0, W, H);

        // Grid
        if (showGrid) {
            ctx.strokeStyle = 'rgba(40,70,100,0.4)';
            ctx.lineWidth = 0.5;
            const gStep = 50;
            for (let x = 0; x < W; x += gStep) {
                ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke();
            }
            for (let y = 0; y < H; y += gStep) {
                ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
            }
            // Centre crosshair
            ctx.strokeStyle = 'rgba(0,200,120,0.2)';
            ctx.lineWidth = 1;
            ctx.setLineDash([4, 4]);
            ctx.beginPath(); ctx.moveTo(W / 2, 0); ctx.lineTo(W / 2, H); ctx.stroke();
            ctx.beginPath(); ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke();
            ctx.setLineDash([]);
        }

        if (!points || points.length === 0) return;

        // Compute data bounds for auto-scale
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (const p of points) {
            if (p.x < minX) minX = p.x;
            if (p.x > maxX) maxX = p.x;
            if (p.y < minY) minY = p.y;
            if (p.y > maxY) maxY = p.y;
        }

        const pad = 30;
        const rangeX = maxX - minX || 1;
        const rangeY = maxY - minY || 1;
        const scaleX = (W - 2 * pad) / rangeX;
        const scaleY = (H - 2 * pad) / rangeY;
        const scale = Math.min(scaleX, scaleY);
        const offX = pad + ((W - 2 * pad) - rangeX * scale) / 2;
        const offY = pad + ((H - 2 * pad) - rangeY * scale) / 2;

        const r = Math.max(0.5, pointSize / 2);

        // Batch render using ImageData for large datasets
        if (points.length > 50000 && pointSize <= 2) {
            const imgData = ctx.getImageData(0, 0, W, H);
            const data = imgData.data;
            const alpha = Math.round(opacity * 255);

            for (const p of points) {
                const px = Math.round(offX + (p.x - minX) * scale);
                const py = Math.round(offY + (p.y - minY) * scale);
                if (px < 0 || px >= W || py < 0 || py >= H) continue;

                let cr, cg, cb;
                if (colorByTime) {
                    const hue = 120 + p.t * 240; // green → blue
                    [cr, cg, cb] = hslToRgb(hue % 360, 90, 65);
                } else {
                    if (p.pol === 1) { cr = 0; cg = 230; cb = 120; }   // positive: teal
                    else             { cr = 255; cg = 60; cb = 60; }    // negative: red
                }

                const idx = (py * W + px) * 4;
                data[idx]     = cr;
                data[idx + 1] = cg;
                data[idx + 2] = cb;
                data[idx + 3] = alpha;
            }
            ctx.putImageData(imgData, 0, 0);
        } else {
            // Canvas arc rendering for smaller sets or larger point sizes
            ctx.save();
            for (const p of points) {
                const px = offX + (p.x - minX) * scale;
                const py = offY + (p.y - minY) * scale;
                if (px < -r || px > W + r || py < -r || py > H + r) continue;

                let colour;
                if (colorByTime) {
                    const hue = (120 + p.t * 240) % 360;
                    colour = `hsla(${hue},90%,65%,${opacity})`;
                } else {
                    if (p.pol === 1) colour = `rgba(0,230,120,${opacity})`;
                    else             colour = `rgba(255,60,60,${opacity})`;
                }

                ctx.fillStyle = colour;
                ctx.beginPath();
                ctx.arc(px, py, r, 0, Math.PI * 2);
                ctx.fill();
            }
            ctx.restore();
        }

        // Axis labels
        ctx.fillStyle = 'rgba(120,160,200,0.7)';
        ctx.font = '11px JetBrains Mono, monospace';
        ctx.textAlign = 'left';
        ctx.fillText(`x: ${minX.toFixed(1)} → ${maxX.toFixed(1)}`, 8, H - 20);
        ctx.textAlign = 'right';
        ctx.fillText(`y: ${minY.toFixed(1)} → ${maxY.toFixed(1)}`, W - 8, H - 20);

        // Event count
        ctx.textAlign = 'right';
        ctx.fillStyle = 'rgba(0,200,120,0.5)';
        ctx.font = '10px JetBrains Mono, monospace';
        ctx.fillText(`${points.length.toLocaleString()} events`, W - 8, 16);
    }

    return { render };
})();
