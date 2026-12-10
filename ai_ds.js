/* ===== YOLO VISION OBJECT DETECTION (TIGHT SILHOUETTE) & DATA SCIENCE ANALYTICS ===== */
(function () {
  const T = THREE;

  window.createDSStore = function () {
    return {
      hist: [],
      pwmStats: { lSum: 0, rSum: 0, n: 0, peak: 0 },
      traj: [],
      hits: [],
      decCounts: { forward: 0, turn: 0, escape: 0, stop: 0 },
      clsCounts: { car: 0, person: 0, traffic_light: 0, building: 0, tree: 0, obstacle: 0 },
      confSum: 0,
      confN: 0,
      inferSum: 0,
      inferN: 0,
      totalSamples: 0,
      lastRecT: -1
    };
  };

  const BOX_EDGES = [
    [0,1],[1,3],[3,2],[2,0],
    [4,5],[5,7],[7,6],[6,4],
    [0,4],[1,5],[2,6],[3,7]
  ];

  // Tight 3D->2D YOLO-style detector + wide 8m physical-width open-path scanner
  window.runYoloDetector = function (robotCam, OBS, cityEnts, S, rayFn, enabled) {
    const t0 = performance.now();
    const out = {
      boxes: [],
      leftFree: 8,
      centerFree: 8,
      rightFree: 8,
      bestDir: 1,
      wideDir: 1,
      openAngle: 0,
      openDist: 8,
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

    // 1. Physical robot-width (0.33m) corridor scanner up to 8m across [-150°, +150°]
    function passableDist(ang) {
      const ca = Math.cos(ang), sa = -Math.sin(ang);
      const px = -Math.sin(ang), pz = -Math.cos(ang);
      let minD = 8;
      for (const lat of [-0.165, 0, 0.165]) {
        const ox = S.x + px * lat - ca * 0.04;
        const oz = S.z + pz * lat - sa * 0.04;
        minD = Math.min(minD, rayFn(ox, oz, ca, sa));
      }
      return Math.max(0, minD - 0.16);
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

    let bestOff = 0, bestScore = -99, bestDist = out.centerFree;
    for (let i = -12; i <= 12; i++) {
      const angOff = i * 0.218;
      const d = passableDist(S.th + angOff);
      const capped = Math.min(d, 4.5);
      const forwardBias = out.centerFree >= 1.1 ? (0.65 - Math.abs(angOff) * 0.45) : (-Math.abs(angOff) * 0.18);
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

    // 2. Collect candidate objects (city entities + scenario obstacles)
    const items = [];
    if (cityEnts && cityEnts.length) {
      for (const e of cityEnts) items.push(e);
    }
    for (let idx = 4; idx < OBS.length; idx++) {
      const o = OBS[idx];
      items.push({
        x: o.x, z: o.z, w: o.w, d: o.d, h: 0.20,
        cls: o.vz ? 'car' : 'obstacle', vz: o.vz || 0
      });
    }

    const v = new T.Vector3();
    const camV = new T.Vector3();
    for (const item of items) {
      const dx = item.x - camPos.x, dz = item.z - camPos.z;
      const centerDist = Math.hypot(dx, dz);
      const maxRange = item.cls === 'building' || item.cls === 'tree' ? 6.5 : 5.2;
      if (centerDist > maxRange) continue;
      if (dx * fx + dz * fz < -Math.max(item.w, item.d) * 0.5) continue;

      // Occlusion test from camera to object center (ignore if fully behind an earlier solid wall/building)
      const dirLen = centerDist || 1e-6;
      const rayHit = rayFn(camPos.x, camPos.z, dx / dirLen, dz / dirLen);
      const nearEst = Math.max(0.02, centerDist - Math.max(item.w, item.d) * 0.55);
      if (item.cls !== 'traffic_light' && rayHit + 0.18 < nearEst) continue;

      const hx = item.w / 2, hz = item.d / 2, yMin = item.cls === 'traffic_light' ? 0.38 : 0.0, yMax = item.h || 0.20;
      const corners = [];
      for (const sx of [-hx, hx]) {
        for (const sz of [-hz, hz]) {
          for (const sy of [yMin, yMax]) {
            corners.push([item.x + sx, sy, item.z + sz]);
          }
        }
      }

      // Sample every edge at 5 steps so partially-clipped large boxes hug the exact visible silhouette!
      let minX = 1e9, minY = 1e9, maxX = -1e9, maxY = -1e9, visPts = 0;
      for (const [ia, ib] of BOX_EDGES) {
        const a = corners[ia], b = corners[ib];
        for (let s = 0; s <= 4; s++) {
          const t = s * 0.25;
          v.set(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t);
          camV.copy(v).applyMatrix4(robotCam.matrixWorldInverse);
          if (camV.z > -0.025) continue; // strictly in front of near plane
          v.project(robotCam);
          if (v.x < -1.15 || v.x > 1.15 || v.y < -1.15 || v.y > 1.15) continue;
          const px = (v.x * 0.5 + 0.5) * W;
          const py = (-v.y * 0.5 + 0.5) * H;
          minX = Math.min(minX, px); maxX = Math.max(maxX, px);
          minY = Math.min(minY, py); maxY = Math.max(maxY, py);
          visPts++;
        }
      }
      if (visPts < 3) continue;

      const cx0 = Math.max(1, Math.min(W - 2, minX));
      const cy0 = Math.max(1, Math.min(H - 2, minY));
      const cx1 = Math.max(2, Math.min(W - 1, maxX));
      const cy1 = Math.max(2, Math.min(H - 1, maxY));
      const boxW = cx1 - cx0, boxH = cy1 - cy0;
      if (boxW < 7 || boxH < 7) continue;

      const cls = item.cls || 'obstacle';
      const nearDist = Math.max(0.05, centerDist - Math.min(hx, hz));
      const conf = Math.max(0.68, Math.min(0.99, 0.98 - nearDist * 0.055));
      const danger = nearDist < 0.50 && cls !== 'building' && cls !== 'tree' && cls !== 'traffic_light';
      if ((cls === 'car' || cls === 'person') && nearDist < 1.35) {
        // Check if roughly ahead in camera center
        const cxN = ((cx0 + cx1) * 0.5) / W;
        if (cxN > 0.22 && cxN < 0.78) out.movingAhead = true;
      }

      out.boxes.push({
        cls,
        state: item.state || '',
        conf,
        distM: nearDist,
        x: cx0, y: cy0, w: boxW, h: boxH,
        danger
      });
    }

    out.boxes.sort((a, b) => b.distM - a.distM);
    if (out.boxes.length > 8) out.boxes = out.boxes.slice(-8);

    const elapsed = performance.now() - t0;
    out.inferMs = Math.max(5.2, Math.min(19.5, 6.8 + out.boxes.length * 0.8 + elapsed));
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

    g.font = 'bold 9.5px ui-monospace, monospace';
    for (const b of det.boxes) {
      let col = '#2fd3a0';
      if (b.cls === 'person') col = '#f472b6';
      else if (b.cls === 'car') col = '#f59e0b';
      else if (b.cls === 'building') col = '#38bdf8';
      else if (b.cls === 'tree') col = '#22c55e';
      else if (b.cls === 'traffic_light') {
        col = b.state === 'RED' ? '#ff4444' : (b.state === 'YELLOW' ? '#facc15' : '#22c55e');
      }
      if (b.danger) col = '#ff5c5c';

      g.strokeStyle = col;
      g.lineWidth = 1.5;
      g.strokeRect(b.x, b.y, b.w, b.h);

      const tk = Math.min(7, b.w * 0.25, b.h * 0.25);
      g.lineWidth = 2.4;
      g.beginPath();
      g.moveTo(b.x, b.y + tk); g.lineTo(b.x, b.y); g.lineTo(b.x + tk, b.y);
      g.moveTo(b.x + b.w - tk, b.y); g.lineTo(b.x + b.w, b.y); g.lineTo(b.x + b.w, b.y + tk);
      g.moveTo(b.x, b.y + b.h - tk); g.lineTo(b.x, b.y + b.h); g.lineTo(b.x + tk, b.y + b.h);
      g.moveTo(b.x + b.w - tk, b.y + b.h); g.lineTo(b.x + b.w, b.y + b.h); g.lineTo(b.x + b.w, b.y + b.h - tk);
      g.stroke();

      const stStr = b.state ? ` ${b.state}` : '';
      const lbl = `${b.cls}${stStr} ${b.conf.toFixed(2)} · ${b.distM.toFixed(1)}m`;
      const tw = g.measureText(lbl).width + 7;
      const ly = b.y > 13 ? b.y - 12 : b.y + 1;
      g.fillStyle = col;
      g.fillRect(b.x, ly, Math.min(tw, W - b.x - 1), 12);
      g.fillStyle = '#071018';
      g.fillText(lbl, b.x + 3, ly + 9.5);
    }

    // Open-path corridor reticle
    const ox = det.openXNorm * W;
    const laneCol = det.openDist < 0.40 ? '#f5b942' : '#2fd3a0';
    g.save();
    g.strokeStyle = laneCol;
    g.lineWidth = 1.5;
    g.setLineDash([4, 3]);
    g.beginPath();
    g.moveTo(W * 0.5, H - 18);
    g.lineTo(ox, H * 0.44);
    g.stroke();
    g.setLineDash([]);
    g.fillStyle = laneCol;
    g.beginPath();
    g.arc(ox, H * 0.44, 4, 0, Math.PI * 2);
    g.fill();
    g.fillText(`OPEN ${det.openDist.toFixed(1)}m`, Math.max(4, Math.min(W - 58, ox - 24)), H * 0.44 - 7);
    g.restore();

    const dirTxt = Math.abs(det.openAngle) < 0.22
      ? '▲ OPEN STRAIGHT'
      : (det.openAngle > 0 ? '◀ TAKE LEFT GAP' : '▶ TAKE RIGHT GAP');
    g.fillStyle = 'rgba(10, 16, 24, 0.82)';
    g.fillRect(3, H - 17, W - 6, 14);
    g.fillStyle = det.centerFree < 0.35 ? '#ff7b7b' : '#2fd3a0';
    g.fillText(`YOLO PATH: ${dirTxt} (${det.openDist.toFixed(1)}m)`, 7, H - 6.5);
  };

  window.recordDSSample = function (DS, S, SCAN, det, SN) {
    if (!DS || !S) return;
    if (S.t - DS.lastRecT < 0.25) return;
    DS.lastRecT = S.t;
    DS.totalSamples++;

    const minObs = Math.min(SCAN.front, SCAN.rear, SN.sf.ok ? SN.sf.cm : 800, SN.sb.ok ? SN.sb.cm : 800);
    const visCenterCm = Math.min(800, det.centerFree * 100);
    let dType = 'forward';
    if (/turning|align|Line/.test(S.dec)) dType = 'turn';
    else if (/back|revers|escape/.test(S.dec)) dType = 'escape';
    else if (/stop|RED|YELLOW|EMERGENCY|fault/.test(S.dec)) dType = 'stop';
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

    const pwmL = Math.max(0, Math.min(1, Math.abs(S.pl || 0) / 255));
    const pwmR = Math.max(0, Math.min(1, Math.abs(S.pr || 0) / 255));
    DS.pwmStats.lSum += pwmL;
    DS.pwmStats.rSum += pwmR;
    DS.pwmStats.n++;
    DS.pwmStats.peak = Math.max(DS.pwmStats.peak, pwmL, pwmR);

    DS.hist.push({
      t: S.t,
      front: Math.min(400, SCAN.front),
      vis: Math.min(400, visCenterCm),
      minObs: Math.min(400, minObs),
      spd: Math.abs(S.v || 0) * 100,
      acc: (S.accel || 0),
      pwmL,
      pwmR,
      pwmLDir: Math.sign(S.pl || 0),
      pwmRDir: Math.sign(S.pr || 0),
      steer: S.steerDeg || 0,
      det: det.boxes.length,
      conf: avgConf,
      col: S.inCol ? 1 : 0
    });
    if (DS.hist.length > 220) DS.hist.shift();

    DS.traj.push({ x: S.x, z: S.z, st: S.inCol ? 2 : (dType === 'turn' || dType === 'escape' ? 1 : 0) });
    if (DS.traj.length > 480) DS.traj.shift();

    for (const id in SN) {
      const q = SN[id];
      if (q.ok && q.hit < 6.0) {
        const an = S.th + q.off + q.ang;
        DS.hits.push({ x: q.ox + Math.cos(an) * q.hit, z: q.oz - Math.sin(an) * q.hit });
        if (DS.hits.length > 500) DS.hits.shift();
      }
    }
  };

  window.renderDataScience = function (DS, S, OBS, P, obsWallsFn, arenaRadius, cityEnts) {
    const kpiEl = document.getElementById('ds_kpi');
    const tsCv = document.getElementById('ds_ts');
    const mapCv = document.getElementById('ds_map');
    const barCv = document.getElementById('ds_bar');
    const pwmCv = document.getElementById('ds_pwm');
    if (!kpiEl || !tsCv || !mapCv || !barCv || !pwmCv) return;

    const netDisp = Math.hypot(S.x - (-1.8), S.z - 0.45);
    const pathEff = S.dist > 0.05 ? Math.min(100, (netDisp / S.dist) * 100) : 0;
    const colFreePct = DS.totalSamples > 0
      ? Math.max(0, (1 - DS.hist.filter(h => h.col).length / Math.max(1, DS.hist.length)) * 100)
      : 100;
    const avgConf = DS.confN > 0 ? (DS.confSum / DS.confN) : 0;
    const avgInfer = DS.inferN > 0 ? (DS.inferSum / DS.inferN) : 0;
    const avgSpd = S.t > 0.1 ? (S.vs / S.t) : 0;
    const avgPwmL = DS.pwmStats.n ? DS.pwmStats.lSum / DS.pwmStats.n : 0;
    const avgPwmR = DS.pwmStats.n ? DS.pwmStats.rSum / DS.pwmStats.n : 0;

    kpiEl.innerHTML = [
      ['Collision-Free Rate', `${colFreePct.toFixed(1)}%`],
      ['YOLO Avg Confidence', DS.confN ? `${(avgConf * 100).toFixed(1)}% (${DS.confN} det)` : '0 det'],
      ['YOLO Inference Latency', `${avgInfer.toFixed(1)} ms`],
      ['Speed / Accel', `${Math.abs(S.v || 0).toFixed(2)} m/s · ${(S.accel || 0).toFixed(2)} m/s²`],
      ['Mean Speed', `${avgSpd.toFixed(2)} m/s`],
      ['Motor PWM · L / R (0–1)', `${(Math.abs(S.pl || 0) / 255).toFixed(2)} / ${(Math.abs(S.pr || 0) / 255).toFixed(2)}`],
      ['Mean PWM · L / R (0–1)', `${avgPwmL.toFixed(2)} / ${avgPwmR.toFixed(2)} · peak ${DS.pwmStats.peak.toFixed(2)}`],
      ['Path Distance', `${S.dist.toFixed(1)} m (${pathEff.toFixed(0)}% net)`]
    ].map(([l, v]) => `<div class="kpi"><div class="kl">${l}</div><div class="kv">${v}</div></div>`).join('');

    // 1. Time-Series Chart
    {
      const g = tsCv.getContext('2d'), w = tsCv.width, h = tsCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      g.strokeStyle = '#1f2d3d'; g.lineWidth = 1;
      for (let y = 20; y < h - 16; y += 26) {
        g.beginPath(); g.moveTo(28, y); g.lineTo(w - 6, y); g.stroke();
      }
      const maxY = 400;
      const stopY = h - 18 - (Math.min(maxY, P.stop) / maxY) * (h - 32);
      g.strokeStyle = 'rgba(255,92,92,0.7)'; g.setLineDash([4, 4]);
      g.beginPath(); g.moveTo(28, stopY); g.lineTo(w - 6, stopY); g.stroke();
      g.setLineDash([]);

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

      g.fillStyle = '#8a9bb0'; g.font = '10px monospace';
      g.fillText('400', 2, 20); g.fillText('0', 12, h - 16);
      g.fillStyle = '#38bdf8'; g.fillText('■ US Front', 30, 11);
      g.fillStyle = '#2fd3a0'; g.fillText('■ YOLO Clear', 105, 11);
      g.fillStyle = '#f5b942'; g.fillText('■ Speed×3', 195, 11);
    }

    // 2. Normalized PWM duty history, from 0.00 (off) to 1.00 (full).
    {
      const g = pwmCv.getContext('2d'), w = pwmCv.width, h = pwmCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      const top = 20, bottom = h - 18, span = bottom - top;
      g.strokeStyle = '#344456'; g.lineWidth = 1;
      for (let i = 0; i <= 4; i++) {
        const y = top + span * i / 4;
        g.beginPath(); g.moveTo(28, y); g.lineTo(w - 6, y); g.stroke();
        g.fillStyle = '#8a9bb0'; g.font = '9px monospace';
        g.fillText((1 - i / 4).toFixed(2), 0, y + 3);
      }
      const pts = DS.hist.slice(-90);
      function pwmLine(key, col) {
        if (pts.length < 2) return;
        g.strokeStyle = col; g.lineWidth = 1.8; g.beginPath();
        pts.forEach((p, i) => {
          const x = 28 + (i / (pts.length - 1)) * (w - 36);
          const y = bottom - Math.max(0, Math.min(1, p[key] || 0)) * span;
          if (!i) g.moveTo(x, y); else g.lineTo(x, y);
        });
        g.stroke();
      }
      pwmLine('pwmL', '#38bdf8'); pwmLine('pwmR', '#f5b942');
      g.fillStyle = '#38bdf8'; g.fillText('■ Left PWM', 30, 11);
      g.fillStyle = '#f5b942'; g.fillText('■ Right PWM', 115, 11);
      g.fillStyle = '#8a9bb0'; g.fillText('duty cycle · 0.00 to 1.00', 220, 11);
    }

    // 3. 2D Spatial Map
    {
      const g = mapCv.getContext('2d'), w = mapCv.width, h = mapCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      const R = arenaRadius || 5;
      const pad = 10, sz = Math.min(w, h) - pad * 2;
      const ox = (w - sz) / 2, oy = (h - sz) / 2;
      const toX = x => ox + ((x + R) / (2 * R)) * sz;
      const toY = z => oy + ((z + R) / (2 * R)) * sz;

      g.strokeStyle = '#192634'; g.lineWidth = 1;
      for (let m = -Math.floor(R); m <= Math.floor(R); m++) {
        g.beginPath(); g.moveTo(toX(m), oy); g.lineTo(toX(m), oy + sz); g.stroke();
        g.beginPath(); g.moveTo(ox, toY(m)); g.lineTo(ox + sz, toY(m)); g.stroke();
      }

      if (cityEnts && cityEnts.length) {
        for (const e of cityEnts) {
          g.fillStyle = e.cls === 'building' ? '#475569' : e.cls === 'tree' ? '#22c55e' : e.cls === 'car' ? '#f59e0b' : e.cls === 'person' ? '#f472b6' : '#22c55e';
          const x0 = toX(e.x - e.w / 2), y0 = toY(e.z - e.d / 2);
          const x1 = toX(e.x + e.w / 2), y1 = toY(e.z + e.d / 2);
          g.fillRect(x0, y0, Math.max(2, x1 - x0), Math.max(2, y1 - y0));
        }
      }

      OBS.forEach((o, i) => {
        g.fillStyle = i < 4 ? '#64748b' : (o.vz ? '#e0a030' : '#c0603a');
        for (const p of obsWallsFn(o)) {
          const x0 = toX(o.x + p.dx - p.w / 2), y0 = toY(o.z + p.dz - p.d / 2);
          const x1 = toX(o.x + p.dx + p.w / 2), y1 = toY(o.z + p.dz + p.d / 2);
          g.fillRect(x0, y0, Math.max(1.5, x1 - x0), Math.max(1.5, y1 - y0));
        }
      });

      g.fillStyle = 'rgba(56, 189, 248, 0.45)';
      for (const hp of DS.hits) g.fillRect(toX(hp.x) - 1, toY(hp.z) - 1, 2, 2);

      for (let i = 1; i < DS.traj.length; i++) {
        const a = DS.traj[i - 1], b = DS.traj[i];
        g.strokeStyle = b.st === 2 ? '#ff5c5c' : (b.st === 1 ? '#f5b942' : '#2fd3a0');
        g.lineWidth = 1.8;
        g.beginPath(); g.moveTo(toX(a.x), toY(a.z)); g.lineTo(toX(b.x), toY(b.z)); g.stroke();
      }

      const rx = toX(S.x), rz = toY(S.z);
      g.fillStyle = '#ffffff';
      g.beginPath(); g.arc(rx, rz, 4, 0, Math.PI * 2); g.fill();
      g.strokeStyle = '#2fd3a0'; g.lineWidth = 2;
      g.beginPath(); g.moveTo(rx, rz); g.lineTo(rx + Math.cos(S.th) * 11, rz - Math.sin(S.th) * 11); g.stroke();

      g.fillStyle = '#8a9bb0'; g.font = '10px monospace';
      g.fillText('2D Map: City + Trajectory + US Cloud', 8, 12);
    }

    // 4. Decision & YOLO Class Bar Chart
    {
      const g = barCv.getContext('2d'), w = barCv.width, h = barCv.height;
      g.clearRect(0, 0, w, h);
      g.fillStyle = '#0b1016'; g.fillRect(0, 0, w, h);
      const items = [
        ['Fwd', DS.decCounts.forward, '#2fd3a0'],
        ['Turn', DS.decCounts.turn, '#f5b942'],
        ['Stop', DS.decCounts.stop, '#ff5c5c'],
        ['car', DS.clsCounts.car || 0, '#f59e0b'],
        ['pers', DS.clsCounts.person || 0, '#f472b6'],
        ['TL', DS.clsCounts.traffic_light || 0, '#22c55e'],
        ['bldg', DS.clsCounts.building || 0, '#38bdf8'],
        ['tree', DS.clsCounts.tree || 0, '#22c55e']
      ];
      const maxV = Math.max(1, ...items.map(it => it[1]));
      const bw = (w - 24) / items.length;
      g.font = '9.5px monospace';
      items.forEach(([lbl, val, col], idx) => {
        const x = 14 + idx * bw;
        const bh = (val / maxV) * (h - 36);
        g.fillStyle = col;
        g.fillRect(x + 3, h - 18 - bh, bw - 8, bh);
        g.fillStyle = '#dce6f0';
        g.fillText(String(val), x + 4, h - 22 - bh);
        g.fillStyle = '#8a9bb0';
        g.fillText(lbl, x + 4, h - 5);
      });
    }
  };
})();
