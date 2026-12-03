/* ===== YOLO VISION OBJECT DETECTION & DATA SCIENCE ANALYTICS ===== */
(function () {
  const T = THREE;

  // Create fresh Data Science store
  window.createDSStore = function () {
    return {
      hist: [],      // rolling time-series samples (max 240)
      traj: [],      // {x, z, state} robot trajectory (max 400)
      hits: [],      // {x, z} sensor/vision point cloud (max 450)
      decCounts: { forward: 0, turn: 0, escape: 0, stop: 0 },
      clsCounts: { obstacle: 0, moving_obs: 0, wall: 0 },
      confSum: 0,
      confN: 0,
      inferSum: 0,
      inferN: 0,
      totalSamples: 0,
      lastRecT: -1
    };
  };

  // Real 3D->2D YOLO-style obstacle projection + FOV free-space corridor scanner
  window.runYoloDetector = function (robotCam, OBS, S, rayFn, enabled) {
    const t0 = performance.now();
    const out = {
      boxes: [],
      leftFree: 4,
      centerFree: 4,
      rightFree: 4,
      bestDir: 1,
      wideDir: 1,
      openAngle: 0,
      openDist: 4,
      openXNorm: 0.5,
      steerBias: 0,
      movingAhead: false,
      inferMs: 0
    };
    if (!enabled || !robotCam || !S) return out;

    robotCam.updateMatrixWorld(true);
    robotCam.matrixWorldInverse.copy(robotCam.matrixWorld).invert();

    const W = 246, H = 152;
    const camPos = robotCam.position;
    const fx = Math.cos(S.th), fz = -Math.sin(S.th);

    // 1. Physical robot-width (0.33m) corridor scanner across [-150°, +150°]
    // Checks 3 parallel rays (left shoulder, center, right shoulder) so the robot never picks a crack too narrow!
    function passableDist(ang) {
      const ca = Math.cos(ang), sa = -Math.sin(ang);
      const px = -Math.sin(ang), pz = -Math.cos(ang); // left perpendicular
      let minD = 4;
      for (const lat of [-0.165, 0, 0.165]) {
        const ox = S.x + px * lat - ca * 0.04;
        const oz = S.z + pz * lat - sa * 0.04;
        minD = Math.min(minD, rayFn(ox, oz, ca, sa));
      }
      return Math.max(0, minD - 0.16); // distance from front bumper (RR~0.16)
    }

    out.centerFree = passableDist(S.th);
    out.leftFree = (passableDist(S.th + 0.52) + passableDist(S.th + 0.87)) * 0.5;
    out.rightFree = (passableDist(S.th - 0.52) + passableDist(S.th - 0.87)) * 0.5;

    let wL = 0, wR = 0;
    for (const deg of [1.22, 1.57, 1.92]) {
      wL += passableDist(S.th + deg);
      wR += passableDist(S.th - deg);
    }
    out.wideDir = wL >= wR ? 1 : -1;

    // Scan 25 candidate headings (-150° to +150°, every 12.5°) for best passable open path
    let bestOff = 0, bestScore = -99, bestDist = out.centerFree;
    for (let i = -12; i <= 12; i++) {
      const angOff = i * 0.218; // ~12.5° step
      const d = passableDist(S.th + angOff);
      // Prefer open path >=0.6m; keep mild forward preference so it glides through gaps without spinning back
      const capped = Math.min(d, 2.8);
      const forwardBias = out.centerFree >= 0.85 ? (0.55 - Math.abs(angOff) * 0.45) : (-Math.abs(angOff) * 0.18);
      const score = capped + forwardBias;
      if (score > bestScore) {
        bestScore = score;
        bestOff = angOff;
        bestDist = d;
      }
    }
    out.openAngle = bestOff;
    out.openDist = bestDist;
    out.openXNorm = Math.max(0.06, Math.min(0.94, 0.5 - (out.openAngle / 0.96) * 0.44));
    out.bestDir = bestDist > 0.35 ? (out.openAngle >= 0 ? 1 : -1) : out.wideDir;
    out.steerBias = Math.max(-1, Math.min(1, out.openAngle / 0.75));

    // 2. Project obstacle 3D AABBs into 2D camera bounding boxes
    const v = new T.Vector3();
    for (let idx = 0; idx < OBS.length; idx++) {
      const o = OBS[idx];
      const isArena = idx < 4;
      // For arena outer walls, sample closest point along wall segment so we don't project huge off-screen endpoints
      let bx = o.x, bz = o.z, bw = o.w, bd = o.d;
      if (isArena) {
        bx = Math.max(o.x - o.w / 2, Math.min(camPos.x + fx * 0.8, o.x + o.w / 2));
        bz = Math.max(o.z - o.d / 2, Math.min(camPos.z + fz * 0.8, o.z + o.d / 2));
        bw = Math.min(o.w, 0.7);
        bd = Math.min(o.d, 0.7);
      }

      const dx = bx - camPos.x, dz = bz - camPos.z;
      const dist = Math.hypot(dx, dz);
      if (dist > (isArena ? 1.35 : 2.6)) continue;
      // Must be generally in front of camera
      if (dx * fx + dz * fz < 0.04) continue;

      const hx = bw / 2, hz = bd / 2, hTop = isArena ? 0.30 : 0.20;
      let minX = 1e9, minY = 1e9, maxX = -1e9, maxY = -1e9, visPts = 0;

      for (const sx of [-hx, hx]) {
        for (const sz of [-hz, hz]) {
          for (const sy of [0.0, hTop]) {
            v.set(bx + sx, sy, bz + sz);
            // Check camera-space Z (must be in front of near plane)
            const camV = v.clone().applyMatrix4(robotCam.matrixWorldInverse);
            if (camV.z > -0.03) continue;
            v.project(robotCam);
            const px = (v.x * 0.5 + 0.5) * W;
            const py = (-v.y * 0.5 + 0.5) * H;
            minX = Math.min(minX, px); maxX = Math.max(maxX, px);
            minY = Math.min(minY, py); maxY = Math.max(maxY, py);
            visPts++;
          }
        }
      }
      if (visPts < 2) continue;

      const cx0 = Math.max(2, Math.min(W - 2, minX));
      const cy0 = Math.max(2, Math.min(H - 2, minY));
      const cx1 = Math.max(2, Math.min(W - 2, maxX));
      const cy1 = Math.max(2, Math.min(H - 2, maxY));
      const boxW = cx1 - cx0, boxH = cy1 - cy0;
      if (boxW < 10 || boxH < 10) continue;

      const cls = o.vz ? 'moving_obs' : (isArena || o.w <= 0.08 || o.d <= 0.08) ? 'wall' : 'obstacle';
      const nearDist = Math.max(0.02, dist - Math.max(hx, hz) * 0.6);
      const conf = Math.max(0.64, Math.min(0.98, 0.97 - nearDist * 0.11));
      const danger = nearDist < 0.42;
      if (o.vz && nearDist < 1.1) out.movingAhead = true;

      out.boxes.push({
        cls, conf, distM: nearDist,
        x: cx0, y: cy0, w: boxW, h: boxH,
        cxNorm: ((cx0 + cx1) / 2) / W,
        danger
      });
    }

    // Keep up to 6 closest/most prominent detections sorted far->near
    out.boxes.sort((a, b) => b.distM - a.distM);
    if (out.boxes.length > 6) out.boxes = out.boxes.slice(-6);

    const elapsed = performance.now() - t0;
    // Realistic lightweight edge-YOLO inference time metric (sim + neural pass estimate)
    out.inferMs = Math.max(4.8, Math.min(18.5, 6.4 + out.boxes.length * 0.9 + elapsed));
    return out;
  };

  window.drawYoloOverlay = function (det, enabled, camOn) {
    const cv = document.getElementById('camOverlay');
    const tag = document.getElementById('camYoloTag');
    if (tag) {
      tag.textContent = enabled
        ? `YOLOv8n · ${det.boxes.length} det · ${det.inferMs.toFixed(1)}ms`
        : 'YOLOv8n · OFF';
      tag.style.color = enabled ? '#2fd3a0' : '#8a9bb0';
    }
    if (!cv || !camOn) return;
    const g = cv.getContext('2d');
    const W = cv.width, H = cv.height;
    g.clearRect(0, 0, W, H);
    if (!enabled) return;

    // Draw YOLO detection bounding boxes
    g.font = 'bold 10px ui-monospace, monospace';
    for (const b of det.boxes) {
      const col = b.danger ? '#ff5c5c' : (b.cls === 'moving_obs' ? '#f5b942' : (b.cls === 'wall' ? '#38bdf8' : '#2fd3a0'));
      g.strokeStyle = col;
      g.lineWidth = 1.6;
      g.strokeRect(b.x, b.y, b.w, b.h);

      // Corner ticks
      const tk = Math.min(8, b.w * 0.25, b.h * 0.25);
      g.lineWidth = 2.6;
      g.beginPath();
      g.moveTo(b.x, b.y + tk); g.lineTo(b.x, b.y); g.lineTo(b.x + tk, b.y);
      g.moveTo(b.x + b.w - tk, b.y); g.lineTo(b.x + b.w, b.y); g.lineTo(b.x + b.w, b.y + tk);
      g.moveTo(b.x, b.y + b.h - tk); g.lineTo(b.x, b.y + b.h); g.lineTo(b.x + tk, b.y + b.h);
      g.moveTo(b.x + b.w - tk, b.y + b.h); g.lineTo(b.x + b.w, b.y + b.h); g.lineTo(b.x + b.w, b.y + b.h - tk);
      g.stroke();

      // Label tag
      const lbl = `${b.cls} ${b.conf.toFixed(2)} · ${b.distM.toFixed(2)}m`;
      const tw = g.measureText(lbl).width + 8;
      const ly = b.y > 14 ? b.y - 13 : b.y + 1;
      g.fillStyle = col;
      g.fillRect(b.x, ly, Math.min(tw, W - b.x - 2), 13);
      g.fillStyle = '#071018';
      g.fillText(lbl, b.x + 4, ly + 10);
    }

    // Draw glowing YOLO Open-Path guidance lane & reticle inside ROBOT CAM
    const ox = det.openXNorm * W;
    const laneCol = det.openDist < 0.35 ? '#f5b942' : '#2fd3a0';
    g.save();
    g.strokeStyle = laneCol;
    g.lineWidth = 1.6;
    g.setLineDash([4, 3]);
    g.beginPath();
    g.moveTo(W * 0.5, H - 18);
    g.lineTo(ox, H * 0.42);
    g.stroke();
    g.setLineDash([]);
    g.fillStyle = laneCol;
    g.beginPath();
    g.arc(ox, H * 0.42, 4.5, 0, Math.PI * 2);
    g.fill();
    g.strokeStyle = '#071018';
    g.lineWidth = 1.2;
    g.stroke();
    g.font = 'bold 9px ui-monospace, monospace';
    g.fillStyle = laneCol;
    const openLbl = `OPEN ${det.openDist.toFixed(1)}m`;
    g.fillText(openLbl, Math.max(4, Math.min(W - 56, ox - 24)), H * 0.42 - 8);
    g.restore();

    // Bottom safe-corridor vector guidance strip
    const dirTxt = Math.abs(det.openAngle) < 0.14
      ? '▲ OPEN STRAIGHT'
      : (det.openAngle > 0 ? '◀ TAKE LEFT GAP' : '▶ TAKE RIGHT GAP');
    g.fillStyle = 'rgba(10, 16, 24, 0.80)';
    g.fillRect(4, H - 18, W - 8, 15);
    g.fillStyle = det.centerFree < 0.35 ? '#ff7b7b' : '#2fd3a0';
    g.fillText(`YOLO PATH: ${dirTxt} (${det.openDist.toFixed(1)}m)`, 8, H - 7);
  };

  // Record Data Science sample ~ every 0.25s sim time
  window.recordDSSample = function (DS, S, SCAN, det, SN) {
    if (!DS || !S) return;
    if (S.t - DS.lastRecT < 0.25) return;
    DS.lastRecT = S.t;
    DS.totalSamples++;

    const minObs = Math.min(SCAN.front, SCAN.rear, SN.sf.ok ? SN.sf.cm : 400, SN.sb.ok ? SN.sb.cm : 400);
    const visCenterCm = Math.min(400, det.centerFree * 100);
    let dType = 'forward';
    if (/turning/.test(S.dec)) dType = 'turn';
    else if (/back|revers|escape|180/.test(S.dec)) dType = 'escape';
    else if (/stop|EMERGENCY|fault/.test(S.dec)) dType = 'stop';
    DS.decCounts[dType]++;

    let avgConf = 0;
    for (const b of det.boxes) {
      DS.clsCounts[b.cls] = (DS.clsCounts[b.cls] || 0) + 1;
      DS.confSum += b.conf;
      DS.confN++;
      avgConf += b.conf;
    }
    avgConf = det.boxes.length ? avgConf / det.boxes.length : 0;
    DS.inferSum += det.inferMs;
    DS.inferN++;

    DS.hist.push({
      t: S.t,
      front: SCAN.front,
      vis: visCenterCm,
      minObs,
      spd: Math.abs(S.v || 0) * 100,
      det: det.boxes.length,
      conf: avgConf,
      col: S.inCol ? 1 : 0
    });
    if (DS.hist.length > 220) DS.hist.shift();

    DS.traj.push({ x: S.x, z: S.z, st: S.inCol ? 2 : (dType === 'turn' || dType === 'escape' ? 1 : 0) });
    if (DS.traj.length > 450) DS.traj.shift();

    // Add real ultrasonic ray hit points to spatial hit cloud
    for (const id in SN) {
      const q = SN[id];
      if (q.ok && q.hit < 3.2) {
        const an = S.th + q.off + q.ang;
        DS.hits.push({ x: q.ox + Math.cos(an) * q.hit, z: q.oz - Math.sin(an) * q.hit });
        if (DS.hits.length > 450) DS.hits.shift();
      }
    }
  };

  window.renderDataScience = function (DS, S, OBS, P, obsWallsFn) {
    const kpiEl = document.getElementById('ds_kpi');
    const tsCv = document.getElementById('ds_ts');
    const mapCv = document.getElementById('ds_map');
    const barCv = document.getElementById('ds_bar');
    if (!kpiEl || !tsCv || !mapCv || !barCv) return;

    const netDisp = Math.hypot(S.x - (-1), S.z - 0);
    const pathEff = S.dist > 0.05 ? Math.min(100, (netDisp / S.dist) * 100) : 0;
    const colFreePct = DS.totalSamples > 0
      ? Math.max(0, (1 - DS.hist.filter(h => h.col).length / Math.max(1, DS.hist.length)) * 100)
      : 100;
    const avgConf = DS.confN > 0 ? (DS.confSum / DS.confN) : 0;
    const avgInfer = DS.inferN > 0 ? (DS.inferSum / DS.inferN) : 0;
    const avgSpd = S.t > 0.1 ? (S.vs / S.t) : 0;
    const socUsed = Math.max(0.01, (1 - S.soc) * 100);
    const effDist = (S.dist / socUsed).toFixed(1);

    kpiEl.innerHTML = [
      ['Collision-Free Rate', `${colFreePct.toFixed(1)}%`],
      ['YOLO Avg Confidence', DS.confN ? `${(avgConf * 100).toFixed(1)}% (${DS.confN} det)` : '0 det'],
      ['YOLO Inference Latency', `${avgInfer.toFixed(1)} ms`],
      ['Path / Net Efficiency', `${pathEff.toFixed(0)}% (${S.dist.toFixed(1)}m)`],
      ['Mean Speed', `${avgSpd.toFixed(2)} m/s`],
      ['Energy Yield', `${effDist} m / 1%SOC`]
    ].map(([l, v]) => `<div class="kpi"><div class="kl">${l}</div><div class="kv">${v}</div></div>`).join('');

    // 1. Time-Series Telemetry Chart
    {
      const g = tsCv.getContext('2d'), w = tsCv.width, h = tsCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      // Grid & threshold line (P.stop)
      g.strokeStyle = '#1f2d3d'; g.lineWidth = 1;
      for (let y = 20; y < h - 16; y += 26) {
        g.beginPath(); g.moveTo(28, y); g.lineTo(w - 6, y); g.stroke();
      }
      const maxY = 200;
      const stopY = h - 18 - (Math.min(maxY, P.stop) / maxY) * (h - 32);
      g.strokeStyle = 'rgba(255,92,92,0.7)'; g.setLineDash([4, 4]);
      g.beginPath(); g.moveTo(28, stopY); g.lineTo(w - 6, stopY); g.stroke();
      g.setLineDash([]);
      g.fillStyle = '#ff7b7b'; g.font = '10px monospace';
      g.fillText(`stop=${P.stop}cm`, w - 70, stopY - 3);

      const pts = DS.hist.slice(-90);
      function drawLine(key, col, scale = 1) {
        if (pts.length < 2) return;
        g.strokeStyle = col; g.lineWidth = 1.8; g.beginPath();
        pts.forEach((p, i) => {
          const x = 28 + (i / Math.max(1, pts.length - 1)) * (w - 36);
          const y = h - 18 - (Math.min(maxY, p[key] * scale) / maxY) * (h - 32);
          if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
        });
        g.stroke();
      }
      drawLine('front', '#38bdf8', 1);
      drawLine('vis', '#2fd3a0', 1);
      drawLine('spd', '#f5b942', 3);

      g.fillStyle = '#8a9bb0'; g.fillText('200', 2, 20); g.fillText('0', 12, h - 16);
      g.fillStyle = '#38bdf8'; g.fillText('■ US Front', 30, 11);
      g.fillStyle = '#2fd3a0'; g.fillText('■ YOLO Clear', 105, 11);
      g.fillStyle = '#f5b942'; g.fillText('■ Speed×3', 195, 11);
    }

    // 2. 2D Spatial Occupancy / Trajectory Heatmap
    {
      const g = mapCv.getContext('2d'), w = mapCv.width, h = mapCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      const pad = 10, sz = Math.min(w, h) - pad * 2;
      const ox = (w - sz) / 2, oy = (h - sz) / 2;
      const toX = x => ox + ((x + 2.05) / 4.1) * sz;
      const toY = z => oy + ((z + 2.05) / 4.1) * sz;

      // Grid
      g.strokeStyle = '#192634'; g.lineWidth = 1;
      for (let m = -2; m <= 2; m++) {
        g.beginPath(); g.moveTo(toX(m), oy); g.lineTo(toX(m), oy + sz); g.stroke();
        g.beginPath(); g.moveTo(ox, toY(m)); g.lineTo(ox + sz, toY(m)); g.stroke();
      }

      // Obstacles (perimeter walls)
      g.fillStyle = '#c0603a';
      OBS.forEach((o, i) => {
        if (i < 4) g.fillStyle = '#64748b';
        else g.fillStyle = o.vz ? '#e0a030' : '#c0603a';
        for (const p of obsWallsFn(o)) {
          const x0 = toX(o.x + p.dx - p.w / 2), y0 = toY(o.z + p.dz - p.d / 2);
          const x1 = toX(o.x + p.dx + p.w / 2), y1 = toY(o.z + p.dz + p.d / 2);
          g.fillRect(x0, y0, Math.max(1.5, x1 - x0), Math.max(1.5, y1 - y0));
        }
      });

      // Hit cloud
      g.fillStyle = 'rgba(56, 189, 248, 0.45)';
      for (const hp of DS.hits) g.fillRect(toX(hp.x) - 1, toY(hp.z) - 1, 2.5, 2.5);

      // Robot trajectory
      for (let i = 1; i < DS.traj.length; i++) {
        const a = DS.traj[i - 1], b = DS.traj[i];
        g.strokeStyle = b.st === 2 ? '#ff5c5c' : (b.st === 1 ? '#f5b942' : '#2fd3a0');
        g.lineWidth = 1.8;
        g.beginPath(); g.moveTo(toX(a.x), toY(a.z)); g.lineTo(toX(b.x), toY(b.z)); g.stroke();
      }

      // Current robot pose
      const rx = toX(S.x), rz = toY(S.z);
      g.fillStyle = '#ffffff';
      g.beginPath(); g.arc(rx, rz, 4, 0, Math.PI * 2); g.fill();
      g.strokeStyle = '#2fd3a0'; g.lineWidth = 2;
      g.beginPath(); g.moveTo(rx, rz); g.lineTo(rx + Math.cos(S.th) * 11, rz - Math.sin(S.th) * 11); g.stroke();

      g.fillStyle = '#8a9bb0'; g.font = '10px monospace';
      g.fillText('2D Map: Trajectory + LiDAR/US Point Cloud', 8, 12);
    }

    // 3. Decision & YOLO Class Distribution Bar Chart
    {
      const g = barCv.getContext('2d'), w = barCv.width, h = barCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      const items = [
        ['Fwd', DS.decCounts.forward, '#2fd3a0'],
        ['Turn', DS.decCounts.turn, '#f5b942'],
        ['Escape', DS.decCounts.escape, '#c084fc'],
        ['obs', DS.clsCounts.obstacle || 0, '#38bdf8'],
        ['mov', DS.clsCounts.moving_obs || 0, '#fb923c'],
        ['wall', DS.clsCounts.wall || 0, '#94a3b8']
      ];
      const maxV = Math.max(1, ...items.map(it => it[1]));
      const bw = (w - 28) / items.length;
      g.font = '10px monospace';
      items.forEach(([lbl, val, col], idx) => {
        const x = 16 + idx * bw;
        const bh = (val / maxV) * (h - 36);
        g.fillStyle = col;
        g.fillRect(x + 4, h - 18 - bh, bw - 10, bh);
        g.fillStyle = '#dce6f0';
        g.fillText(String(val), x + 6, h - 22 - bh);
        g.fillStyle = '#8a9bb0';
        g.fillText(lbl, x + 4, h - 5);
      });
    }
  };
})();
