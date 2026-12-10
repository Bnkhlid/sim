const T = THREE, $ = s => document.querySelector(s), D = Math.PI / 180;

/* ===== CENTRAL HARDWARE CONFIG (single source of truth for table, wires, validation, simulation, wiring page) ===== */
const PINS = [
  ['HC-SR04 Front', 'TRIG', 16, 'out'],
  ['HC-SR04 Front', 'ECHO', 34, 'in'],
  ['HC-SR04 Rear',  'TRIG', 4,  'out'],
  ['HC-SR04 Rear',  'ECHO', 36, 'in'],
  ['HC-SR04 Left',  'TRIG', 16, 'out'],
  ['HC-SR04 Left',  'ECHO', 0,  'in'],
  ['HC-SR04 Right', 'TRIG', 4,  'out'],
  ['HC-SR04 Right', 'ECHO', 1,  'in'],
  ['Servo Front',   'SIGNAL', 17, 'pwm'],
  ['Servo Rear',    'SIGNAL', 5,  'pwm'],
  ['L298N', 'IN1', 27, 'out'],
  ['L298N', 'IN2', 14, 'out'],
  ['L298N', 'IN3', 26, 'out'],
  ['L298N', 'IN4', 25, 'out'],
  ['L298N', 'ENA (PWM)', 32, 'pwm'],
  ['L298N', 'ENB (PWM)', 33, 'pwm'],
  ['OLED SSD1306', 'SDA', 21, 'i2c'],
  ['OLED SSD1306', 'SCL', 22, 'i2c'],
  ['MPU6050', 'SDA', 21, 'i2c'],
  ['MPU6050', 'SCL', 22, 'i2c'],
  ['Buzzer', '+', 23, 'out'],
  ['LED', 'Anode', 19, 'out'],
  ['Button 1', 'OUT', 13, 'in'],
  ['Button 2', 'OUT', 39, 'in'],
  ['HC-05 Bluetooth', 'TXD', 35, 'in'],
  ['HC-05 Bluetooth', 'RXD', 18, 'out'],
  ['Line Track',    'L',   12, 'in'],
  ['Line Track',    'C',   2,  'in'],
  ['Line Track',    'R',   15, 'in'],
  ['Light Sensor',  'DO',  3,  'in']
];

const HW = { div: true, gnd: true };
const VALID = new Set([0, 1, 2, 3, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35, 36, 39]);
const pin = (c, p) => PINS.find(r => r[0] === c && r[1] === p);

function validate() {
  const v = [], seen = {};
  for (const [c, p, g, ty] of PINS) {
    if (ty !== 'i2c' && p !== 'TRIG') (seen[g] = seen[g] || []).push({ c, p, lbl: `${c} ${p}` });
    if (g >= 6 && g <= 11) v.push({ l: 'err', c, m: `GPIO${g} (${c} ${p}) is wired to internal SPI flash` });
    else if (!VALID.has(g)) v.push({ l: 'err', c, m: `GPIO${g} (${c} ${p}) does not exist / reserved` });
    if (g >= 34 && g <= 39 && ty !== 'in' && ty !== 'i2c') v.push({ l: 'err', c, m: `GPIO${g} is input-only but ${c} ${p} needs an output` });
    if (p === 'ECHO' && !HW.div) v.push({ l: 'err', c, m: `${c} ECHO is 5 V; no voltage divider → exceeds ESP32 3.3 V GPIO limit` });
  }
  for (const g in seen) {
    if (seen[g].length > 1) {
      const names = seen[g].map(x => x.lbl).join(' / ');
      for (const item of seen[g]) {
        v.push({ l: 'err', c: item.c, m: `GPIO${g} conflict: ${names}` });
      }
    }
  }
  if (!HW.gnd) v.push({ l: 'err', c: '*', m: 'No common ground between battery/L298N and ESP32: motor control invalid' });
  return v;
}
let VAL = validate();

/* ===== SIMULATION STATE ===== */
let maxSpeedLimit = 70; // User-selected max speed (cm/s, e.g. 60, 70, 80, 100) — ramps automatically from 0
const TRACK = .19, ACC = .24, DECEL = .85, MANUAL_ACC = .55, MANUAL_DECEL = 1.05, DT = 1 / 120, RR = .155;
let S, OBS = [], mode = 'auto', running = true, est = false, FAIL = '', man = 's', LOG = [], SER = [], SAMP = [], M = {};
let manualL = 0, manualR = 0;
let tapMode = false, goalPlacement = false, currentGoal = null, goalMarker = null, goalPathLine = null;
let camOn = true, yoloOn = true, activeView = 'lab', detectionView = false;
let curScenario = 'city', activeRoute = 'outer', optTrafficStop = true, optLineFollow = false, isDay = true;
let DET = { boxes: [], leftFree: 8, centerFree: 8, rightFree: 8, bestDir: 1, steerBias: 0, movingAhead: false, inferMs: 0 };
let DS = typeof window.createDSStore === 'function' ? window.createDSStore() : null;
let LINE = { l: 0, c: 0, r: 0, onLine: false }, LIGHT_PCT = 88, TL_AHEAD = { state: 'NONE', dist: 99 };
let buzzMuted = false, buzzOn = false, buzzState = 'off', buzzMinCm = 800;
const SERVO_CTRL = { sf: { mode: 'auto', targetDeg: 0 }, sb: { mode: 'auto', targetDeg: 0 } };
let audioCtx = null, buzzOsc = null, buzzGain = null;

function ensureAudio() {
  try {
    if (!audioCtx) {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (!AC) return;
      audioCtx = new AC();
      buzzOsc = audioCtx.createOscillator();
      buzzGain = audioCtx.createGain();
      buzzOsc.type = 'square';
      buzzOsc.frequency.value = 2250;
      buzzGain.gain.value = 0;
      buzzOsc.connect(buzzGain);
      buzzGain.connect(audioCtx.destination);
      buzzOsc.start();
    }
    if (audioCtx.state === 'suspended') audioCtx.resume();
  } catch (_) {}
}
window.addEventListener('pointerdown', ensureAudio, { passive: true });
window.addEventListener('keydown', ensureAudio, { passive: true });

// Four HC-SR04 sensors: Front & Rear on SG90 servos + Left & Right side ultrasonics
const SN = {
  sf: { k: 'front', off: 0,           a: .155,  b: 0,     ry: .087, tip: .013, t: 'HC-SR04 Front', sv: 'Servo Front', ang: 0, dir: 1, head: null },
  sb: { k: 'rear',  off: Math.PI,     a: -.155, b: 0,     ry: .087, tip: .013, t: 'HC-SR04 Rear',  sv: 'Servo Rear',  ang: 0, dir: 1, head: null },
  sl: { k: 'left',  off: Math.PI / 2, a: 0,     b: .092,  ry: .060, tip: .013, t: 'HC-SR04 Left',  sv: null,          ang: 0, dir: 1, head: null },
  sr: { k: 'right', off: -Math.PI / 2,a: 0,     b: -.092, ry: .060, tip: .013, t: 'HC-SR04 Right', sv: null,          ang: 0, dir: 1, head: null }
};

// Cached directional readings derived from Front/Rear servo ultrasonics + dedicated Left/Right ultrasonics (up to 800 cm)
const SCAN = { front: 800, left: 800, right: 800, rear: 800, leftT: 0, rightT: 0, frontTh: 0 };

const P = { stop: 45, side: 20, speed: 255, turnSpeed: 165, turnMs: 550, sweep: 65, servoDps: 280 };

const DEF = `// Structured Autonomous while() Loop:
// Lane-Center Keeping + Traffic Light Stop/Go + Zero Car/Pedestrian Collisions + Left/Right/Front/Rear Ultrasonics
while (true) {
  if (st.revUntil > t) return { l: -p.speed * .55, r: -p.speed * .55, d: 'escape: reversing' };
  if (!s.ok.front) return { l: 0, r: 0, d: 'front sensor fault: safe stop' };

  // Light sensor (LDR): cap max speed slightly in night dark mode & turn headlights ON
  const maxSpd = s.light.dark ? Math.min(p.speed, 175) : p.speed;
  const laneSteer = raw => {
    const target = Math.max(-0.36, Math.min(0.36, raw));
    const previous = Number.isFinite(st.laneSteer) ? st.laneSteer : 0;
    st.laneSteer = previous + (target - previous) * 0.24;
    return st.laneSteer;
  };
  const laneCorrection = () => {
    const lateral = Math.max(-0.12, Math.min(0.12, (s.lane?.crossTrack || 0) * 0.34));
    return s.lane.headingErr * 0.14 + lateral - (s.w || 0) * 0.045;
  };

  if (s.lane && s.lane.goalReached) {
    return { l: 0, r: 0, d: 'goal reached: stopped' };
  }

  // Give vehicles and pedestrians priority over traffic-light approach behavior.
  if (s.lane && s.lane.aheadCls) {
    const gap = s.lane.aheadDist;
    const stopDist = 0.90 + (Math.abs(s.v || 0) ** 2) / (2 * 0.85);
    if (gap <= stopDist) {
      return { l: 0, r: 0, d: 'yielding to ' + s.lane.aheadCls + ': stopped' };
    }
    if (gap < 2.4) {
      const approach = Math.max(0.20, Math.min(1, (gap - stopDist) / (2.4 - stopDist)));
      const slowSpd = maxSpd * approach;
      const stSlow = laneSteer(laneCorrection());
      return { l: slowSpd * (1 - stSlow), r: slowSpd * (1 + stSlow), d: 'slowing for ' + s.lane.aheadCls };
    }
  }

  // === CITY STRUCTURED DRIVING MODE (strict center-of-lane discipline, no random wandering!) ===
  if (s.lane && s.lane.active) {
    // 1) Traffic Light Stop & Slow Approach before crosswalk
    if (s.trafficStop && (s.traffic.state === 'RED' || s.traffic.state === 'YELLOW')) {
      if (s.traffic.dist <= 0.30) {
        return { l: 0, r: 0, d: 'traffic light ' + s.traffic.state + ': stopped at crosswalk' };
      }
      if (s.traffic.dist < 1.55) {
        const approachSpd = maxSpd * Math.max(0.28, (s.traffic.dist - 0.25) / 1.30);
        const stBrk = laneSteer(laneCorrection());
        return { l: approachSpd * (1 - stBrk), r: approachSpd * (1 + stBrk), d: 'traffic light ' + s.traffic.state + ': slowing' };
      }
    }

    // Keep a sensor-based stop for non-city obstacles too.
    if (s.front < p.stop + 15) {
      const gapAngle = s.vis ? s.vis.openAngle : 0;
      const hasSafeGap = s.vis && !s.vis.moving && s.vis.openDist > 0.75
        && (Math.abs(gapAngle) > 0.10 || s.vis.centerFree > 0.80);
      if (hasSafeGap && s.front <= 18 && s.ok.rear && s.rear > 40) {
        const backSpeed = maxSpd * 0.16;
        return { l: -backSpeed, r: -backSpeed, d: 'backing away from close obstacle' };
      }
      if (hasSafeGap && s.front > 18) {
        const avoidSteer = laneSteer(gapAngle * 0.36);
        const clearance = Math.max(0.12, Math.min(0.38, (s.front / 100 - 0.14) * 0.75));
        const avoidSpeed = maxSpd * clearance;
        return {
          l: avoidSpeed * (1 - avoidSteer),
          r: avoidSpeed * (1 + avoidSteer),
          d: 'avoiding fixed obstacle through open gap'
        };
      }
      return { l: 0, r: 0, d: 'yielding to ' + (s.lane.aheadCls || 'obstacle ahead') + ': stopped' };
    }
    if (s.front < p.stop + 55) {
      const slowSpd = maxSpd * Math.max(0.30, (s.front / 100 - 0.55) / 0.85);
      const stSlow = laneSteer(laneCorrection());
      return { l: slowSpd * (1 - stSlow), r: slowSpd * (1 + stSlow), d: 'slowing for ' + (s.lane.aheadCls || 'traffic ahead') };
    }

    // 3) Center-of-Lane Steering (IR Line Track assist + Lane-Loop Guidance + Side Ultrasonic Margin)
    let desiredSteer = laneCorrection();
    if (s.lineFollow && s.lane.cornerAng < 0.25) {
      const { l, c, r } = s.line;
      if (l && !c && !r) desiredSteer += 0.025;
      else if (r && !c && !l) desiredSteer -= 0.025;
    }
    // Side sensors do not steer during normal travel; correct only at immediate curb danger.
    if (s.ok.left && s.left < 10) desiredSteer -= 0.01;
    if (s.ok.right && s.right < 10) desiredSteer += 0.01;
    const steer = laneSteer(desiredSteer);

    const cornerFactor = s.lane.cornerAng > 0.35 ? 0.58 : (s.lane.cornerAng > 0.15 ? 0.80 : 1.0);
    const goalFactor = s.lane.goalDist < 1.2 ? Math.max(0.18, s.lane.goalDist / 1.2) : 1;
    const spd = maxSpd * cornerFactor * goalFactor;
    const label = s.lane.cornerAng > 0.28 ? 'lane turn: staying in lane'
      : (s.traffic.state === 'GREEN' ? 'GREEN go: lane center' : 'lane center: cruising');
    return { l: spd * (1 - steer), r: spd * (1 + steer), d: label };
  }

  // === OBSTACLE ARENA FALLBACK (Single / Multiple / Corridor / Deadend / Moving / Random) ===
  const v = s.vis;
  if (s.bump) {
    st.dir = s.left >= s.right ? 1 : -1;
    st.revUntil = t + 260; st.turning = 1; st.turnAt = t;
    return { l: -maxSpd * .6, r: -maxSpd * .6, d: 'bumper contact: backing off' };
  }
  if (v) {
    if (st.turning) {
      if ((Math.abs(v.openAngle) < 0.28 && v.centerFree > 0.45) || (st.turnAt && t - st.turnAt > 2000)) st.turning = 0;
      else return { l: -st.dir * p.turnSpeed * .85, r: st.dir * p.turnSpeed * .85, d: 'YOLO aligning to open gap' };
    }
    if (v.centerFree * 100 < p.stop + 8 || s.front < p.stop || v.moving) {
      if (v.openDist < 0.42 && s.ok.rear && s.rear > p.stop) {
        st.dir = v.bestDir; st.revUntil = t + 300; st.turning = 1; st.turnAt = t;
        return { l: -maxSpd * .7, r: -maxSpd * .7, d: 'trapped: backing out' };
      }
      if (Math.abs(v.openAngle) <= 0.65 && v.openDist > 0.55 && s.front >= p.stop) {
        const b = Math.max(-0.65, Math.min(0.65, v.openAngle * 1.1));
        return { l: maxSpd * (1 - b), r: maxSpd * (1 + b), d: 'YOLO path: taking ' + (b > 0 ? 'left' : 'right') + ' gap' };
      }
      st.dir = v.openAngle >= 0 ? 1 : -1; st.turning = 1; st.turnAt = t;
      return { l: -st.dir * p.turnSpeed * .85, r: st.dir * p.turnSpeed * .85, d: 'YOLO turning to open gap' };
    }
    return { l: maxSpd, r: maxSpd, d: 'path clear: forward' };
  }
  if (st.until > t) return { l: -st.dir * p.turnSpeed, r: st.dir * p.turnSpeed, d: 'turning ' + (st.dir > 0 ? 'left' : 'right') };
  if (s.front < p.stop) { st.dir = s.left >= s.right ? 1 : -1; st.until = t + p.turnMs; return { l: 0, r: 0, d: 'obstacle ' + s.front.toFixed(0) + 'cm' }; }
  return { l: maxSpd, r: maxSpd, d: 'path clear: forward' };
}`;

let CTL = null, CTLERR = '', cst = { until: 0, revUntil: 0, dir: 1, turning: 0, turnAt: 0 };
function compile(src) {
  // Rewrite literal "while (true)" / "while(1)" loop wrapper so single-step controller evaluates cleanly every tick
  const cleanSrc = src.replace(/^\s*while\s*\(\s*(?:true|1)\s*\)\s*\{([\s\S]*)\}\s*$/m, '$1');
  try { CTL = new Function('s', 'p', 'st', 't', cleanSrc); CTLERR = ''; }
  catch (e) { CTLERR = e.message; }
}

function lg(t, m, ty = 'ctl') {
  LOG.push({ t: S ? S.t : 0, m, ty });
  if (LOG.length > 400) LOG.shift();
}

const rnd = sd => () => (sd = (sd * 1664525 + 1013904223) >>> 0) / 4294967296;
const W = (x, z, w, d) => ({ x, z, w, d, vx: 0, vz: 0, st: 1 });
const arena = (h = 2) => [W(0, -h - .025, h * 2 + .1, .05), W(0, h + .025, h * 2 + .1, .05), W(-h - .025, 0, .05, h * 2), W(h + .025, 0, .05, h * 2)];
const SC = {
  city: () => [],
  single: () => [W(1, 0, .3, .3)],
  multiple: () => [W(.8, .15, .25, .25), W(1.4, -.3, .3, .2), W(.5, -.6, .2, .3), W(1.5, .7, .3, .3)],
  corridor: () => [W(1.1, -.3, 1.5, .05), W(1.1, .3, 1.5, .05), W(1.1, 1, .3, .3)],
  deadend: () => [W(1.2, -.5, .05, 1), W(1.2, .5, .05, 1), W(1.7, 0, .05, 1.05)],
  moving: () => { const o = W(1, 0, .25, .25); o.vz = .18; o.st = 0; return [o]; },
  random: () => {
    const r = rnd(+$('#seed').value || 1);
    return Array.from({ length: 6 }, () => W(.6 + r() * 1.3, (r() - .5) * 2.4, .15 + r() * .3, .15 + r() * .3));
  }
};

function load(n) {
  clearGoal();
  goalPlacement = false;
  $('#goalBtn')?.classList.remove('on');
  $('#c')?.classList.remove('placing');
  curScenario = n;
  const isCity = n === 'city';
  OBS = arena(isCity ? 15 : 2).concat((SC[n] || SC.city)());
  S = {
    x: isCity ? -2.65 : -1, z: isCity ? 0.58 : 0, th: 0,
    vl: 0, vr: 0, pl: 0, pr: 0, v: 0, w: 0, accel: 0,
    dirStr: 'STOP', steerDeg: 0, headDeg: 0,
    t: 0, dist: 0, col: 0, inCol: false, soc: 1, dec: '', steps: 0, vs: 0, turns: 0
  };
  cst = { until: 0, revUntil: 0, dir: 1, turning: 0, turnAt: 0 };
  if (typeof window.createDSStore === 'function') DS = window.createDSStore();
  SN.sf.ang = SERVO_CTRL.sf.mode === 'manual' ? SERVO_CTRL.sf.targetDeg * D : 0; SN.sf.dir = 1;
  SN.sb.ang = SERVO_CTRL.sb.mode === 'manual' ? SERVO_CTRL.sb.targetDeg * D : 0; SN.sb.dir = 1;
  SN.sl.ang = 0; SN.sr.ang = 0;
  SCAN.front = 800; SCAN.left = 800; SCAN.right = 800; SCAN.rear = 800; SCAN.leftT = 0; SCAN.rightT = 0; SCAN.frontTh = 0;
  lg(0, `Scenario "${n}" loaded`);
  if (typeof fl !== 'undefined') fl.visible = !isCity;
  if (typeof window.setCityVisible === 'function') window.setCityVisible(isCity);
  if (isCity && typeof window.resetCityEnv === 'function') window.resetCityEnv();
  buildObs();
  sense();
  if (SN.sf.ok) { SCAN.front = SN.sf.cm; SCAN.frontTh = S.th; }
  if (SN.sb.ok) SCAN.rear = SN.sb.cm;
  if (SN.sl.ok) SCAN.left = SN.sl.cm;
  if (SN.sr.ok) SCAN.right = SN.sr.cm;
  VAL.forEach(v => lg(0, v.m, 'val'));
  if (typeof drawObsTable === 'function') drawObsTable();
}

/* ===== SENSORS: real 2D ray-casting (5 rays across ±12° cone) including current servo sweep angle ===== */
const WALL_T = 0.025;
function obsWalls(o) {
  if (o.w <= .08 || o.d <= .08) return [{ dx: 0, dz: 0, w: o.w, d: o.d }];
  const t = Math.min(WALL_T, o.w * .3, o.d * .3);
  return [
    { dx: 0, dz: -(o.d - t) / 2, w: o.w, d: t },
    { dx: 0, dz:  (o.d - t) / 2, w: o.w, d: t },
    { dx: -(o.w - t) / 2, dz: 0, w: t, d: Math.max(.005, o.d - 2 * t) },
    { dx:  (o.w - t) / 2, dz: 0, w: t, d: Math.max(.005, o.d - 2 * t) }
  ];
}

function ray(ox, oz, dx, dz) {
  let best = 1e9;
  const checkBox = (wx, wz, hx, hz) => {
    let t0 = 0, t1 = best;
    for (const [a, d, mn, mx] of [[ox, dx, wx - hx, wx + hx], [oz, dz, wz - hz, wz + hz]]) {
      if (Math.abs(d) < 1e-9) { if (a < mn || a > mx) { t0 = 1e9; break; } }
      else {
        let u = (mn - a) / d, v = (mx - a) / d;
        if (u > v) [u, v] = [v, u];
        t0 = Math.max(t0, u);
        t1 = Math.min(t1, v);
      }
    }
    if (t0 <= t1 && t0 < best) best = t0;
  };
  for (const o of OBS) {
    for (const p of obsWalls(o)) checkBox(o.x + p.dx, o.z + p.dz, p.w / 2, p.d / 2);
  }
  if (curScenario === 'city' && typeof window.getCityEntities === 'function') {
    for (const e of window.getCityEntities()) {
      checkBox(e.x, e.z, (e.w || .3) / 2, (e.d || .3) / 2);
    }
  }
  return best;
}

function sense() {
  const f = [Math.cos(S.th), -Math.sin(S.th)], L = [-Math.sin(S.th), -Math.cos(S.th)];
  for (const id in SN) {
    const q = SN[id];
    q.ox = S.x + f[0] * q.a + L[0] * q.b;
    q.oz = S.z + f[1] * q.a + L[1] * q.b;
    let m = 8;
    // Wide ±20° ultrasonic cone (5 rays spaced 10° = 0.175 rad) up to 800 cm (8.0 m)
    for (let i = -2; i <= 2; i++) {
      const an = S.th + q.off + q.ang + i * .175;
      m = Math.min(m, ray(q.ox, q.oz, Math.cos(an), -Math.sin(an)));
    }
    q.hit = m;
    const cm = Math.min(800, Math.max(2, m * 100));
    q.dead = VAL.some(v => v.l === 'err' && (v.c === q.t || v.c === '*')) || FAIL === id;
    q.ok = !q.dead;
    q.cm = q.ok ? Math.round(cm * 3) / 3 : 800;
    q.us = q.ok ? cm * 2 / .0343 : 0;
  }
  if (typeof window.sampleLineTrack === 'function') LINE = window.sampleLineTrack(S);
  if (typeof window.getAmbientLightPct === 'function') LIGHT_PCT = window.getAmbientLightPct();
  if (curScenario === 'city' && typeof window.getAheadTrafficLight === 'function') {
    TL_AHEAD = window.getAheadTrafficLight(S);
  } else {
    TL_AHEAD = { state: 'NONE', dist: 99 };
  }
}

/* ===== PHYSICS: interactive servo sweep/hold, progressive acceleration, angle/direction, collisions ===== */
function step() {
  if (curScenario === 'city' && typeof window.stepCityEnv === 'function') {
    window.stepCityEnv(DT, true, S);
  }

  // Control SG90 servos (sf, sb): auto-sweep or hold user manual target; side sensors (sl, sr) stay fixed at 0°
  const maxRad = Math.max(0, Math.min(90, P.sweep || 0)) * D;
  const dpsRad = Math.max(0, P.servoDps || 0) * D;
  for (const id in SN) {
    const q = SN[id], scCtrl = SERVO_CTRL[id];
    if (!q.sv) { q.ang = 0; continue; }
    const svOk = !VAL.some(v => v.l === 'err' && (v.c === q.sv || v.c === '*'));
    if (!svOk) continue;
    if (scCtrl && scCtrl.mode === 'manual') {
      const tg = Math.max(-90, Math.min(90, scCtrl.targetDeg)) * D;
      const diff = tg - q.ang;
      const maxStep = Math.max(dpsRad, 240 * D) * DT;
      q.ang += Math.abs(diff) <= maxStep ? diff : Math.sign(diff) * maxStep;
    } else if (maxRad === 0) {
      q.ang = 0;
    } else {
      q.ang += q.dir * dpsRad * DT;
      if (q.ang >= maxRad) { q.ang = maxRad; q.dir = -1; }
      else if (q.ang <= -maxRad) { q.ang = -maxRad; q.dir = 1; }
    }
  }

  if (S.steps % 4 === 0) {
    sense();
    // Map dedicated Left/Right ultrasonics + swept Front/Rear servo ultrasonics
    const dTh = Math.abs(Math.atan2(Math.sin(S.th - SCAN.frontTh), Math.cos(S.th - SCAN.frontTh)));
    if (!SN.sf.ok) {
      SCAN.front = 800;
    } else {
      if (Math.abs(SN.sf.ang) <= 30 * D || P.sweep < 30 || SERVO_CTRL.sf.mode === 'manual') {
        SCAN.front = SN.sf.cm;
        SCAN.frontTh = S.th;
      } else if (dTh > 25 * D) {
        SCAN.front = 800;
        SCAN.frontTh = S.th;
      }
    }
    SCAN.left = SN.sl.ok ? SN.sl.cm : 800;
    SCAN.leftT = S.t;
    SCAN.right = SN.sr.ok ? SN.sr.cm : 800;
    SCAN.rightT = S.t;
    if (!SN.sb.ok) {
      SCAN.rear = 800;
    } else if (Math.abs(SN.sb.ang) <= 30 * D || P.sweep < 30 || SERVO_CTRL.sb.mode === 'manual') {
      SCAN.rear = SN.sb.cm;
    }

    const cityEnts = curScenario === 'city' && typeof window.getCityEntities === 'function' ? window.getCityEntities() : [];
    const laneInfo = curScenario === 'city' && typeof window.getLaneGuidance === 'function'
      ? window.getLaneGuidance(S, activeRoute)
      : { active: false, headingErr: 0, cornerAng: 0, crossErr: 0, aheadDist: 9, aheadCls: '' };
    if (typeof syncRobotCam === 'function') syncRobotCam();
    if (typeof window.runYoloDetector === 'function') {
      DET = window.runYoloDetector(robotCam, OBS, cityEnts, S, ray, yoloOn);
    }
    if (typeof window.recordDSSample === 'function' && DS) {
      window.recordDSSample(DS, S, SCAN, DET, SN);
    }

    const s = {
      front: SCAN.front,
      left: SCAN.left,
      right: SCAN.right,
      rear: SCAN.rear,
      v: S.v,
      w: S.w,
      x: S.x,
      z: S.z,
      bump: S.inCol,
      lane: laneInfo,
      line: LINE,
      lineFollow: optLineFollow,
      light: { pct: LIGHT_PCT, dark: LIGHT_PCT < 35 },
      traffic: TL_AHEAD,
      trafficStop: optTrafficStop,
      vis: yoloOn ? {
        leftFree: DET.leftFree,
        centerFree: DET.centerFree,
        rightFree: DET.rightFree,
        bestDir: DET.bestDir,
        wideDir: DET.wideDir,
        openAngle: DET.openAngle,
        openDist: DET.openDist,
        steerBias: DET.steerBias,
        moving: DET.movingAhead,
        count: DET.boxes.length
      } : null,
      ok: {
        front: SN.sf.ok,
        rear: SN.sb.ok,
        left: SN.sl.ok,
        right: SN.sr.ok
      }
    };

    let c = { l: 0, r: 0, d: 'idle' };
    if (est) c = { l: 0, r: 0, d: 'EMERGENCY STOP' };
    else if (VAL.some(v => v.c === '*')) c = { l: 0, r: 0, d: 'invalid wiring: motors disabled' };
    else if (mode === 'man') {
      const m = heldKeys.size
        ? [manualL, manualR]
        : ({ f: [1, 1], b: [-1, -1], l: [-.8, .8], r: [.8, -.8], s: [0, 0] }[man] || [0, 0]);
      c = { l: m[0] * P.speed, r: m[1] * P.speed, d: man === 's' ? 'manual stop' : 'manual ' + man };
    } else if (CTL) {
      try { c = CTL(s, P, cst, S.t * 1000) || c; }
      catch (e) { c = { l: 0, r: 0, d: 'controller error: ' + e.message }; }
    }

    S.pl = Math.max(-255, Math.min(255, c.l || 0));
    S.pr = Math.max(-255, Math.min(255, c.r || 0));
    if (c.d !== S.dec) {
      S.dec = c.d;
      lg(S.t, c.d);
      if (/turning/.test(c.d)) S.turns++;
    }
    if (s.front < M.minF) M.minF = s.front;
  }

  const prevV = S.v || 0;
  const curVmax = maxSpeedLimit / 100;
  for (const [k, tg] of [['vl', S.pl], ['vr', S.pr]]) {
    const t = tg / 255 * curVmax;
    const reversing = t * S[k] < 0;
    const slowing = Math.abs(t) < Math.abs(S[k]) || reversing;
    const rate = mode === 'man'
      ? (slowing ? MANUAL_DECEL : MANUAL_ACC)
      : (slowing ? DECEL : ACC);
    const a = rate * DT;
    S[k] += Math.max(-a, Math.min(a, t - S[k]));
  }
  const v = (S.vl + S.vr) / 2, w = (S.vr - S.vl) / TRACK;
  S.accel = (v - prevV) / DT;
  S.th += w * DT;
  S.x += v * Math.cos(S.th) * DT;
  S.z -= v * Math.sin(S.th) * DT;
  S.dist += Math.abs(v) * DT;
  S.vs += Math.abs(v) * DT;
  S.v = v; S.w = w;
  S.headDeg = ((S.th / D % 360) + 360) % 360;
  S.steerDeg = Math.max(-45, Math.min(45, ((S.vr - S.vl) / Math.max(0.15, curVmax)) * 45));
  if (Math.abs(v) < 0.015 && Math.abs(w) < 0.05) S.dirStr = 'STOP';
  else if (v < -0.02) S.dirStr = 'REVERSE';
  else if (Math.abs(w) > 1.2 && Math.abs(v) < 0.08) S.dirStr = w > 0 ? 'SPIN LEFT' : 'SPIN RIGHT';
  else if (w > 0.25) S.dirStr = 'ARC LEFT';
  else if (w < -0.25) S.dirStr = 'ARC RIGHT';
  else S.dirStr = 'FORWARD';

  for (const o of OBS) if (o.vz) { o.z += o.vz * DT; if (Math.abs(o.z) > 1.4) o.vz *= -1; }

  let hit = false;
  const collideBox = (wx, wz, hw, hd) => {
    const cx = Math.max(wx - hw, Math.min(S.x, wx + hw));
    const cz = Math.max(wz - hd, Math.min(S.z, wz + hd));
    const dx = S.x - cx, dz = S.z - cz, d = Math.hypot(dx, dz);
    if (d < RR) {
      hit = true;
      const n = d || 1e-6;
      S.x += dx / n * (RR - d);
      S.z += dz / n * (RR - d);
      S.vl = S.vr = 0;
    }
  };
  for (const o of OBS) {
    for (const p of obsWalls(o)) collideBox(o.x + p.dx, o.z + p.dz, p.w / 2, p.d / 2);
  }
  if (curScenario === 'city' && typeof window.getCityEntities === 'function') {
    for (const e of window.getCityEntities()) collideBox(e.x, e.z, (e.w || .3) / 2, (e.d || .3) / 2);
  }
  if (hit && !S.inCol) {
    S.col++;
    lg(S.t, `COLLISION #${S.col} at (${S.x.toFixed(2)}, ${S.z.toFixed(2)})`, 'col');
  }
  S.inCol = hit;
  S.soc = Math.max(0, S.soc - (Math.abs(S.pl) + Math.abs(S.pr)) / 510 * DT * 4e-4);
  S.t += DT;
  S.steps++;

  if (est && M.es && Math.abs(v) < .005) {
    lg(S.t, `E-stop: robot stopped ${((S.t - M.es) * 1000).toFixed(0)} ms after command`);
    M.esr = (S.t - M.es) * 1000;
    M.es = 0;
  }

  if (S.steps % 12 === 0) {
    SAMP.push([
      S.t.toFixed(2), SCAN.front.toFixed(1), SCAN.left.toFixed(1), SCAN.right.toFixed(1), SCAN.rear.toFixed(1),
      (SN.sf.ang / D).toFixed(1), (SN.sb.ang / D).toFixed(1),
      S.pl | 0, S.pr | 0, S.x.toFixed(3), S.z.toFixed(3), ((S.th / D % 360 + 360) % 360).toFixed(1),
      '"' + S.dec + '"', S.inCol ? 1 : 0
    ].join(','));
  }
  if (S.steps % 60 === 0) {
    SER.push(`[SIM ${S.t.toFixed(1)}s] F=${SCAN.front.toFixed(0)}(${(SN.sf.ang / D).toFixed(0)}°) L~=${SCAN.left.toFixed(0)} R~=${SCAN.right.toFixed(0)} B=${SCAN.rear.toFixed(0)} Dir=${S.dirStr} Hdg=${S.headDeg.toFixed(0)}° Steer=${S.steerDeg.toFixed(0)}° Line=${LINE.l}${LINE.c}${LINE.r} Ldr=${LIGHT_PCT}% TL=${TL_AHEAD.state}`);
  }
  if (mode === 'test' && !M.end && S.t >= (+$('#dur').value || 45)) {
    M.end = 1;
    running = false;
    $('#run').textContent = '▶ Run';
    const ok = S.col === 0;
    lg(S.t, `Test finished: ${ok ? 'PASS' : 'FAIL'} (${S.col} collisions)`);
    M.res = { ok, t: S.t, col: S.col, dist: S.dist, avg: S.vs / S.t, minF: M.minF, turns: S.turns, es: M.esr };
  }
}

/* ===== 3D SCENE ===== */
const cv = $('#c'), R = new T.WebGLRenderer({ canvas: cv, antialias: true });
R.shadowMap.enabled = true;
const sc = new T.Scene();
sc.background = new T.Color(0x1a2330);
const cam = new T.PerspectiveCamera(50, 1, .01, 50);
const robotCam = new T.PerspectiveCamera(58, 214 / 132, .004, 20);

const hemiLight = new T.HemisphereLight(0xcfe3ff, 0x303840, .85);
sc.add(hemiLight);
const dl = new T.DirectionalLight(0xffffff, .9);
dl.position.set(2.5, 5, 2);
dl.castShadow = false;
dl.shadow.camera.left = dl.shadow.camera.bottom = -6;
dl.shadow.camera.right = dl.shadow.camera.top = 6;
dl.shadow.mapSize.set(2048, 2048);
sc.add(dl);

const fc = document.createElement('canvas');
fc.width = fc.height = 128;
{
  const g = fc.getContext('2d');
  g.fillStyle = '#8a929b'; g.fillRect(0, 0, 128, 128);
  g.fillStyle = '#7d858e'; g.fillRect(0, 0, 64, 64); g.fillRect(64, 64, 64, 64);
  g.strokeStyle = '#6a727b'; g.strokeRect(0, 0, 128, 128);
}
const ft = new T.CanvasTexture(fc);
ft.wrapS = ft.wrapT = T.RepeatWrapping;
ft.repeat.set(8, 8);
const fl = new T.Mesh(new T.PlaneGeometry(4, 4), new T.MeshStandardMaterial({ map: ft }));
fl.rotation.x = -Math.PI / 2;
fl.receiveShadow = true;
sc.add(fl);

const grid = new T.GridHelper(4, 40, 0x2fd3a0, 0x3a4654);
grid.position.y = .001;
sc.add(grid);

const obsG = new T.Group();
sc.add(obsG);
let obsM = [];
function buildObs() {
  obsG.clear();
  const isCity = curScenario === 'city';
  obsM = OBS.map((o, i) => {
    const g = new T.Group();
    const h = i < 4 ? (isCity ? .08 : .3) : .2;
    const matObs = new T.MeshStandardMaterial({ color: i < 4 ? (isCity ? 0x4b5563 : 0xb8c0c8) : o.vz ? 0xe0a030 : 0xc0603a, side: T.DoubleSide });
    for (const p of obsWalls(o)) {
      const m = new T.Mesh(new T.BoxGeometry(p.w, h, p.d), matObs);
      m.castShadow = m.receiveShadow = true;
      m.position.set(p.dx, 0, p.dz);
      g.add(m);
    }
    g.position.set(o.x, h / 2, o.z);
    obsG.add(g);
    return g;
  });
}

const robot = new T.Group();
sc.add(robot);
const click = [];

function bx(w, h, d, c, x, y, z, id, par = robot, met = .3) {
  const m = new T.Mesh(new T.BoxGeometry(w, h, d), new T.MeshStandardMaterial({ color: c, metalness: met, roughness: .6 }));
  m.position.set(x, y, z);
  m.castShadow = true;
  m.userData.id = id;
  par.add(m);
  click.push(m);
  return m;
}
function cy(r, l, c, x, y, z, id, ax = 'x', par = robot, met = .6) {
  const m = new T.Mesh(new T.CylinderGeometry(r, r, l, 20), new T.MeshStandardMaterial({ color: c, metalness: met, roughness: .5 }));
  if (ax === 'x') m.rotation.z = Math.PI / 2;
  if (ax === 'z') m.rotation.x = Math.PI / 2;
  m.position.set(x, y, z);
  m.castShadow = true;
  m.userData.id = id;
  par.add(m);
  click.push(m);
  return m;
}

// Chassis & standoffs
bx(.26, .008, .16, 0x2a2f36, 0, .046, 0, 'chassis');
for (const x of [-.1, .1]) for (const z of [-.06, .06]) cy(.003, .01, 0xaaaaaa, x, .05, z, 'chassis', 'y');

// 4 TT motors & spinning rubber wheels
const wh = [];
for (const x of [-.075, .075]) {
  for (const z of [-.095, .095]) {
    const w = cy(.033, .026, 0x16181b, x, .033, z, 'wheel', 'z', robot, .1);
    // Silver hubcap marker so wheel rotation is visible
    const hub = new T.Mesh(new T.BoxGeometry(.038, .006, .008), new T.MeshStandardMaterial({ color: 0x9aa4b2 }));
    hub.position.set(0, z > 0 ? .012 : -.012, 0);
    hub.userData.id = 'wheel';
    w.add(hub);
    click.push(hub);
    wh.push({ mesh: w, side: z < 0 ? 'l' : 'r' });
    bx(.05, .028, .03, 0xe6c200, x, .042, z * .72, 'motor');
    cy(.006, .016, 0x999999, x, .033, z * .85, 'motor', 'z');
  }
}

// Power, L298N, Breadboard, ESP32, Peripherals
bx(.075, .032, .05, 0x333333, -.07, .066, 0, 'batt');
bx(.075, .003, .05, 0xcc2222, -.07, .084, 0, 'batt');
bx(.016, .012, .01, 0x111111, -.105, .056, -.045, 'sw');
bx(.045, .014, .045, 0xb01818, 0, .057, 0, 'l298n');
bx(.03, .02, .03, 0x101010, 0, .074, 0, 'l298n');
bx(.064, .014, .138, 0xf2f4f7, .068, .057, 0, 'bb');
bx(.003, .002, .134, 0xdc2626, .040, .065, 0, 'bb');
bx(.003, .002, .134, 0x2563eb, .045, .065, 0, 'bb');
bx(.003, .002, .134, 0xdc2626, .096, .065, 0, 'bb');
bx(.003, .002, .134, 0x2563eb, .091, .065, 0, 'bb');
bx(.052, .004, .026, 0x1a1a1a, .07, .066, 0, 'esp32');
bx(.02, .005, .016, 0xb8b8b8, .062, .0705, 0, 'esp32');
bx(.007, .003, .024, 0x6a5020, .092, .0705, 0, 'esp32');
bx(.052, .0035, .003, 0x222222, .07, .0685, .0125, 'esp32');
bx(.052, .0035, .003, 0x222222, .07, .0685, -.0125, 'esp32');
bx(.027, .004, .027, 0x0a1a30, .1, .085, -.052, 'oled');
bx(.02, .003, .012, 0x66ccff, .1, .0875, -.052, 'oled');
bx(.021, .003, .016, 0x20406a, -.1, .05, .045, 'mpu');
// 5V Voltage Regulator (L7805CV TO-220) near battery & power rail
bx(.010, .011, .010, 0x181a1f, -.042, .062, .042, 'reg5v');
bx(.003, .016, .010, 0xd0d6de, -.047, .066, .042, 'reg5v', robot, .85);
// HC-05 Bluetooth Module (blue PCB + gold meander antenna + clear sleeve)
bx(.036, .004, .018, 0x164e9e, -.055, .060, -.048, 'hc05');
bx(.008, .0045, .016, 0xca9a24, -.070, .061, -.048, 'hc05');
bx(.012, .005, .012, 0x0f172a, -.052, .063, -.048, 'hc05');
bx(.004, .003, .004, 0xef4444, -.042, .063, -.044, 'hc05');
cy(.006, .008, 0x111111, .06, .07, .035, 'buzz', 'y');
const buzzCap = new T.Mesh(
  new T.CylinderGeometry(.0045, .0045, .002, 16),
  new T.MeshStandardMaterial({ color: 0x333333, emissive: 0x000000 })
);
buzzCap.position.set(.06, .075, .035);
buzzCap.userData.id = 'buzz';
robot.add(buzzCap);
click.push(buzzCap);
for (const [i, c] of [[0, 0x22ff44], [1, 0xff3030]]) bx(.004, .004, .004, c, .1, .06, .02 + i * .008, 'led');
for (const z of [-.02, 0]) bx(.008, .005, .008, 0x444444, .046, .0715, z, 'btn');
bx(.003, .006, .003, 0xdddddd, .03, .07, .012, 'div');
bx(.003, .006, .003, 0xdddddd, .032, .07, .012, 'div');

// Front-right Camera Module on mast (Turn 7)
bx(.008, .068, .008, 0x1e242c, .105, .084, .055, 'cam');     // support post
bx(.012, .022, .024, 0x151c26, .107, .122, .055, 'cam');     // camera PCB
bx(.010, .012, .012, 0x090c10, .115, .122, .055, 'cam');     // OV2640 housing
cy(.005, .008, 0x2a3442, .122, .122, .055, 'cam', 'x', robot, .8); // lens facing +x forward

// 3-Ch IR Line Tracking Sensor bar mounted low under front nose
bx(.016, .004, .064, 0x111827, .136, .016, 0, 'line_trk');
const irDots = [-.020, 0, .020].map(zOff => {
  const m = new T.Mesh(new T.SphereGeometry(.0035, 10, 8), new T.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0284c7, emissiveIntensity: 0.4 }));
  m.position.set(.136, .021, zOff);
  m.userData.id = 'line_trk';
  robot.add(m); click.push(m);
  return m;
});

// Light Sensor (LDR Photoresistor Module) on front-left top deck
bx(.018, .004, .014, 0x1e3a8a, .096, .068, -.058, 'ldr');
const ldrDome = new T.Mesh(new T.CylinderGeometry(.0045, .0045, .004, 14), new T.MeshStandardMaterial({ color: 0xd97706, emissive: 0x92400e, emissiveIntensity: 0.25 }));
ldrDome.position.set(.096, .072, -.058);
ldrDome.userData.id = 'ldr';
robot.add(ldrDome); click.push(ldrDome);

// Twin Front Headlights (activate automatically at Night / low LDR light)
const headMats = [], headCones = [];
for (const zOff of [-.044, .044]) {
  const hm = new T.MeshStandardMaterial({ color: 0xe5e7eb, emissive: 0xfef08a, emissiveIntensity: 0.15 });
  const bulb = new T.Mesh(new T.CylinderGeometry(.0055, .0055, .006, 12), hm);
  bulb.rotation.z = Math.PI / 2;
  bulb.position.set(.133, .042, zOff);
  robot.add(bulb);
  headMats.push(hm);
  const coneMat = new T.MeshBasicMaterial({ color: 0xfef08a, transparent: true, opacity: 0.09, depthWrite: false, side: T.DoubleSide });
  const cone = new T.Mesh(new T.ConeGeometry(.14, .75, 16, 1, true), coneMat);
  cone.rotation.z = Math.PI / 2;
  cone.position.set(.51, .038, zOff);
  cone.visible = false;
  robot.add(cone);
  headCones.push(cone);
}
const headGlow = new T.PointLight(0xfef08a, 0, 2.2);
headGlow.position.set(.42, .12, 0);
robot.add(headGlow);

// Ultrasonic rays
const rayL = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({ color: 0x2fd3a0 }));
rayL.frustumCulled = false;
sc.add(rayL);

// 2 SG90 Servos (Front & Rear HC-SR04) + 2 Fixed Side HC-SR04 Sensors (Left & Right)
for (const id in SN) {
  const q = SN[id];
  const head = new T.Group();
  head.rotation.y = q.off;
  robot.add(head);
  q.head = head;
  if (q.sv) {
    const svId = id === 'sf' ? 'servo_f' : 'servo_b';
    bx(.022, .020, .012, 0x2060d0, q.a - (id === 'sf' ? .008 : -.008), .058, -q.b, svId);
    head.position.set(q.a, .079, -q.b);
    bx(.006, .004, .020, 0xf2f4f7, 0, -.009, 0, svId, head, .1);
    bx(.006, .010, .006, 0x333333, -.002, -.004, 0, id, head);
    bx(.003, .022, .046, 0x1c4fa0, 0, .008, 0, id, head);
    for (const z of [-.0115, .0115]) cy(.008, .012, 0xc8ccd0, .007, .008, z, id, 'x', head);
  } else {
    // Fixed side HC-SR04 mounted between wheels on left / right deck edge
    head.position.set(q.a, .054, -q.b);
    bx(.006, .012, .028, 0x333333, -.003, -.004, 0, id, head);
    bx(.003, .022, .046, 0x1c4fa0, 0, .006, 0, id, head);
    for (const z of [-.0115, .0115]) cy(.008, .012, 0xc8ccd0, .007, .006, z, id, 'x', head);
  }
}

/* Fixed Wires (do NOT rotate with servo heads) */
const wg = new T.Group();
robot.add(wg);
const WI = [];
function wire(a, b, col, desc, info, lift = .075) {
  const p = [new T.Vector3(...a), new T.Vector3(a[0], lift, a[2]), new T.Vector3(b[0], lift - .012, b[2]), new T.Vector3(...b)];
  const m = new T.Mesh(new T.TubeGeometry(new T.CatmullRomCurve3(p), 24, .0012, 5), new T.MeshStandardMaterial({ color: col }));
  m.userData.wire = WI.length;
  WI.push({ info, desc });
  wg.add(m);
  click.push(m);
}

const sp = { sf: [.132, .062, 0], sb: [-.132, .062, 0], sl: [0, .056, -.084], sr: [0, .056, .084] };
let n = 0;
for (const id in SN) {
  const q = SN[id], nm = q.t, b = sp[id];
  for (const [pn, col] of [['TRIG', 0xe0d030], ['ECHO', 0x30a0ff]]) {
    n++;
    wire([.05 + n * .0035, .0715, n % 2 ? .0125 : -.0125], [b[0], b[1], b[2] + (pn === 'TRIG' ? -.008 : .008)], col, '', () => {
      const r = pin(nm, pn);
      return `${nm} ${pn} ↔ ESP32 GPIO${r[2]} (${r[3] === 'in' ? '5 V echo via divider R1 1k/R2 2k → 3.3 V' : '3.3 V trigger'})`;
    }, .078 + n * .0012);
  }
  wire([.075, .0715, 0], [b[0], b[1] + .004, b[2]], 0xd02020, '', () => `${nm} VCC ← 5 V rail`, .088);
  wire([.08, .0715, 0], [b[0], b[1] - .003, b[2]], 0x111111, '', () => `${nm} GND → common GND`, .052);

  if (q.sv) {
    const svNm = q.sv;
    wire([.062 + n * .003, .0715, id === 'sf' ? .0125 : -.0125], [b[0], .058, b[2] + .006], 0xe879f9, '', () => {
      const r = pin(svNm, 'SIGNAL');
      return `${svNm} SIGNAL ↔ ESP32 GPIO${r[2]} (50 Hz PWM)`;
    }, .084 + n * .001);
  }
}

[['IN1', 0x9040c0], ['IN2', 0xc070e0], ['IN3', 0x30c0a0], ['IN4', 0x70e0c0], ['ENA (PWM)', 0xff8020], ['ENB (PWM)', 0xffa050]].forEach(([p, c], i) => {
  wire([.052, .0685, -.011 + i * .0044], [-.012 + i * .005, .073, 0], c, '', () => {
    const r = pin('L298N', p);
    return `L298N ${p} ↔ ESP32 GPIO${r[2]} (${r[3] === 'pwm' ? 'PWM' : 'digital'})`;
  }, .092);
});
wire([-.035, .084, .01], [-.02, .062, .01], 0xd02020, '', () => 'Battery + → switch → L298N 12V terminal (≈7.4 V, 2×18650)', .1);
wire([-.035, .084, -.01], [-.02, .062, -.01], 0x111111, '', () => 'Battery − → common GND', .1);
wire([.018, .0575, .01], [.05, .0715, .012], 0xd02020, '', () => 'L298N 5V out → ESP32 VIN / 5 V rail', .11);
wire([.018, .0575, -.01], [.05, .0715, -.012], 0x111111, '', () => 'L298N GND ↔ ESP32 GND (common ground)', .11);
wire([.085, .0715, .0125], [.06, .07, .035], 0x34d399, '', () => {
  const r = pin('Buzzer', '+');
  return `Active Buzzer (+) ↔ ESP32 GPIO${r[2]} (proximity alarm)`;
}, .088);
wire([-.042, .062, .042], [.05, .0715, .012], 0xd02020, '', () => 'L7805CV 5V Voltage Regulator OUT → 5V rail & ESP32 VIN', .095);
wire([-.040, .061, -.048], [.055, .0715, -.0125], 0x38bdf8, '', () => {
  const tx = pin('HC-05 Bluetooth', 'TXD'), rx = pin('HC-05 Bluetooth', 'RXD');
  return `HC-05 Bluetooth TXD/RXD ↔ ESP32 GPIO${tx[2]} / GPIO${rx[2]} (UART 3.3V)`;
}, .096);
wire([.065, .0715, .0125], [.136, .018, 0], 0x06b6d4, '', () => {
  const l = pin('Line Track', 'L'), c = pin('Line Track', 'C'), r = pin('Line Track', 'R');
  return `IR Line Track L/C/R ↔ ESP32 GPIO${l[2]} / GPIO${c[2]} / GPIO${r[2]}`;
}, .086);
wire([.085, .0715, -.0125], [.096, .070, -.058], 0xfbbf24, '', () => {
  const d = pin('Light Sensor', 'DO');
  return `LDR Light Sensor DO ↔ ESP32 GPIO${d[2]} (3.3V ambient light input)`;
}, .090);

/* ===== CAMERA & POINTER INTERACTION (orbit, part select, tap-to-place obstacle) ===== */
const C = { az: .9, el: .6, r: 4.2, t: new T.Vector3(), fol: true };
const views = { p: [.9, .6], t: [0, 1.5], f: [Math.PI / 2, .15], r: [-Math.PI / 2, .15], l: [Math.PI, .15], rt: [0, .15] };
function setCam() {
  const tg = C.fol ? new T.Vector3(S.x, .05, S.z) : C.t;
  cam.position.set(
    tg.x + C.r * Math.cos(C.el) * Math.cos(C.az),
    tg.y + C.r * Math.sin(C.el),
    tg.z + C.r * Math.cos(C.el) * Math.sin(C.az)
  );
  cam.lookAt(tg);
}

let drag = null, moved = 0;
cv.addEventListener('pointerdown', e => {
  drag = [e.clientX, e.clientY];
  moved = 0;
  cv.setPointerCapture(e.pointerId);
});
cv.addEventListener('pointermove', e => {
  if (!drag) return;
  const dx = e.clientX - drag[0], dy = e.clientY - drag[1];
  moved += Math.abs(dx) + Math.abs(dy);
  C.az -= dx * .008;
  C.el = Math.max(.05, Math.min(1.55, C.el + dy * .008));
  drag = [e.clientX, e.clientY];
});
cv.addEventListener('wheel', e => {
  e.preventDefault();
  C.r = Math.max(.25, Math.min(42, C.r * (1 + e.deltaY * .001)));
}, { passive: false });

const rc = new T.Raycaster();
const floorPlane = new T.Plane(new T.Vector3(0, 1, 0), 0);

function clearGoal() {
  if (goalMarker) removeSceneObject(goalMarker);
  if (goalPathLine) removeSceneObject(goalPathLine);
  goalMarker = null;
  goalPathLine = null;
  currentGoal = null;
  if (typeof window.clearCityGoal === 'function') window.clearCityGoal();
}

function removeSceneObject(object) {
  sc.remove(object);
  object.traverse(child => {
    child.geometry?.dispose();
    const materials = Array.isArray(child.material) ? child.material : [child.material];
    materials.forEach(material => material?.dispose());
  });
}

function showGoalMarker(x, z, path) {
  if (goalMarker) removeSceneObject(goalMarker);
  if (goalPathLine) removeSceneObject(goalPathLine);
  goalMarker = new T.Group();
  const pole = new T.Mesh(new T.CylinderGeometry(.018, .024, .72, 10), new T.MeshStandardMaterial({ color: 0xe2e8f0, metalness: .35, roughness: .4 }));
  pole.position.y = .36;
  const flagShape = new T.Shape();
  flagShape.moveTo(0, 0);
  flagShape.lineTo(.30, -.08);
  flagShape.lineTo(0, -.19);
  flagShape.closePath();
  const flag = new T.Mesh(new T.ShapeGeometry(flagShape), new T.MeshStandardMaterial({ color: 0xef4444, side: T.DoubleSide, roughness: .6 }));
  flag.position.set(.015, .65, .02);
  const base = new T.Mesh(new T.CylinderGeometry(.09, .11, .025, 16), new T.MeshStandardMaterial({ color: 0xfbbf24, metalness: .4, roughness: .45 }));
  base.position.y = .015;
  goalMarker.add(pole, flag, base);
  goalMarker.position.set(x, 0, z);
  sc.add(goalMarker);

  goalPathLine = new T.Group();
  for (let i = 1; i < path.length; i++) {
    const start = new T.Vector3(path[i - 1].x, .025, path[i - 1].z);
    const end = new T.Vector3(path[i].x, .025, path[i].z);
    const direction = new T.Vector3().subVectors(end, start);
    const length = direction.length();
    if (length < .04) continue;
    const segment = new T.Mesh(
      new T.CylinderGeometry(.018, .018, length, 8),
      new T.MeshBasicMaterial({ color: 0x22d3ee })
    );
    segment.position.copy(start).add(end).multiplyScalar(.5);
    segment.quaternion.setFromUnitVectors(new T.Vector3(0, 1, 0), direction.normalize());
    goalPathLine.add(segment);
  }
  sc.add(goalPathLine);
}

function placeCityGoal(x, z) {
  if (typeof window.setCityGoal !== 'function') return;
  currentGoal = window.setCityGoal(x, z, S);
  activeRoute = currentGoal.routeName;
  $('#routeSelect').value = activeRoute;
  showGoalMarker(currentGoal.x, currentGoal.z, currentGoal.path);
  goalPlacement = false;
  $('#goalBtn').classList.remove('on');
  cv.classList.toggle('placing', tapMode);
  setMode('auto');
  running = true;
  $('#run').textContent = '⏸ Pause';
  lg(S.t, `Goal set on ${activeRoute} route (${currentGoal.distance.toFixed(1)} m ahead)`);
}

function addObstacleAt(x, z) {
  const wCm = Math.max(5, Math.min(200, +($('#ow')?.value || 30)));
  const dCm = Math.max(5, Math.min(200, +($('#od')?.value || 30)));
  const lim = curScenario === 'city' ? 14.8 : 1.85;
  const cx = Math.max(-lim, Math.min(lim, x));
  const cz = Math.max(-lim, Math.min(lim, z));
  OBS.push(W(cx, cz, wCm / 100, dCm / 100));
  buildObs();
  drawObsTable();
  lg(S.t, `Obstacle added (${wCm}×${dCm} cm) at (${cx.toFixed(2)}, ${cz.toFixed(2)})`);
}

cv.addEventListener('pointerup', e => {
  drag = null;
  if (moved > 6) return;
  const b = cv.getBoundingClientRect();
  const ndc = new T.Vector2((e.clientX - b.left) / b.width * 2 - 1, -(e.clientY - b.top) / b.height * 2 + 1);
  rc.setFromCamera(ndc, cam);

  if (goalPlacement) {
    const pt = new T.Vector3();
    if (curScenario === 'city' && rc.ray.intersectPlane(floorPlane, pt)) placeCityGoal(pt.x, pt.z);
    return;
  }

  if (tapMode) {
    const pt = new T.Vector3();
    if (rc.ray.intersectPlane(floorPlane, pt)) {
      addObstacleAt(pt.x, pt.z);
    }
    return;
  }

  const h = rc.intersectObjects(click.filter(m => m.visible && (m.parent !== wg || wg.visible)))[0];
  if (h) {
    const u = h.object.userData;
    sel = u.wire != null ? 'wire:' + u.wire : (u.id || 'esp32');
    tab('Parts');
  }
});

/* ===== UI & TABS ===== */
const INFO = {
  esp32: ['ESP32 DevKit (30-pin)', 'Main controller. 3.3 V GPIO, NOT 5 V tolerant; GPIO34–39 input-only. ~12 mA/pin recommended.', '', () => `mode ${mode}; ${PINS.length} GPIO rows configured; validation errors: ${VAL.filter(v => v.l === 'err').length}`],
  sf: ['HC-SR04 Front (on Servo)', 'Wide-range ultrasonic ranger 2–800 cm (±20° cone), 5 V, ECHO via 1k/2k divider. Mounted on Front SG90 Servo.', 'HC-SR04 Front', () => sl('sf')],
  sb: ['HC-SR04 Rear (on Servo)', 'Wide-range rear ultrasonic ranger 2–800 cm (±20° cone) on Rear SG90 servo.', 'HC-SR04 Rear', () => sl('sb')],
  sl: ['HC-SR04 Left (Side)', 'Continuous left-side ultrasonic ranger 2–800 cm (±20° cone) for curb/lane-edge clearance.', 'HC-SR04 Left', () => sl('sl')],
  sr: ['HC-SR04 Right (Side)', 'Continuous right-side ultrasonic ranger 2–800 cm (±20° cone) for curb/lane-edge clearance.', 'HC-SR04 Right', () => sl('sr')],
  servo_f: ['SG90 Servo Front', `Interactive Front SG90 Servo (±${P.sweep}° auto-sweep or manual angle hold, 50 Hz PWM).`, 'Servo Front', () => `${(SN.sf.ang / D).toFixed(1)}° (${SERVO_CTRL.sf.mode})`],
  servo_b: ['SG90 Servo Rear', `Interactive Rear SG90 Servo (±${P.sweep}° auto-sweep or manual angle hold, 50 Hz PWM).`, 'Servo Rear', () => `${(SN.sb.ang / D).toFixed(1)}° (${SERVO_CTRL.sb.mode})`],
  cam: ['OV2640 Camera Module (Sim)', 'Forward YOLO vision camera mounted on front-right mast, rendered live in ROBOT CAM with tight bounding boxes.', '', () => camOn ? `active (${DET.boxes.length} det)` : 'hidden'],
  line_trk: ['Line Track Sensor (3-Ch IR)', 'Front-mounted 3-channel TCRT5000 reflective IR array (L/C/R) reading the simulated road path. The path is not drawn on the road.', 'Line Track', () => `L:${LINE.l} C:${LINE.c} R:${LINE.r} (${LINE.onLine ? 'ON LINE' : 'off-line'})`],
  ldr: ['Light Sensor (LDR Module)', 'Ambient photoresistor sensor reading street brightness (Day/Night) into while() loop to control headlights & speed.', 'Light Sensor', () => `${LIGHT_PCT}% (${LIGHT_PCT < 35 ? 'NIGHT · Headlights ON' : 'DAY'})`],
  l298n: ['L298N Motor Driver', 'Dual H-bridge, 5–35 V motor supply driving TT motors. PWM duty is normalized from 0.00 (off) to 1.00 (full); direction is shown separately.', 'L298N', () => `${S.dirStr} · PWM L ${(Math.abs(S.pl || 0) / 255).toFixed(2)} (${S.pl < 0 ? 'REV' : S.pl > 0 ? 'FWD' : 'STOP'}) / R ${(Math.abs(S.pr || 0) / 255).toFixed(2)} (${S.pr < 0 ? 'REV' : S.pr > 0 ? 'FWD' : 'STOP'}) · steer ${S.steerDeg.toFixed(0)}°`],
  motor: ['DC Geared Motor (TT)', '3–6 V, ~150–250 mA running, stall ~1 A. Each side’s two motors share one driver channel.', '', () => `wheel speeds L ${S.vl.toFixed(2)} / R ${S.vr.toFixed(2)} m/s · PWM ${(Math.abs(S.pl || 0) / 255).toFixed(2)}/${(Math.abs(S.pr || 0) / 255).toFixed(2)}`],
  wheel: ['Wheel Ø66 mm', 'Rubber wheel, direct on motor shaft; spin animated from simulated speed.', '', () => `v=${(S.v || 0).toFixed(2)} m/s`],
  chassis: ['Chassis Plate', 'Acrylic 260×160 mm with mounting holes.', '', () => 'static'],
  bb: ['Full-size Breadboard (830-tie)', 'Full-size solderless breadboard with +/- power rails; hosts ESP32, 5 V rail, Echo dividers and jumpers.', '', () => 'static'],
  oled: ['SSD1306 OLED 128×64', 'I²C addr 0x3C, 3.3 V.', 'OLED', () => `would show: F:${SCAN.front.toFixed(0)} ${S.dec}`],
  mpu: ['MPU6050 IMU', 'I²C addr 0x68, 3.3 V. Derived from simulation kinematics.', 'MPU6050', () => `gyroZ ${((S.w || 0) / D).toFixed(1)} °/s · yaw ${((S.th / D % 360 + 360) % 360).toFixed(1)}°`],
  buzz: ['Active Buzzer', 'Proximity alarm buzzer: beeps faster as robot approaches an obstacle (<40 cm warn, <25 cm alarm). Can be muted from the top bar.', 'Buzzer', () => `${buzzState}${buzzMuted ? ' (MUTED)' : ''} · nearest ${buzzMinCm.toFixed(0)} cm`],
  led: ['Status LEDs', 'Status LEDs with 220 Ω series resistor.', 'LED', () => 'n/a'],
  btn: ['Push Buttons ×2', 'User input tactile buttons.', 'Button', () => 'released'],
  batt: ['Battery Holder 2×18650', '7.4 V nominal. Simplified linear discharge model.', '', () => `${(6 + 2.4 * S.soc).toFixed(2)} V · ${(S.soc * 100).toFixed(1)} %`],
  sw: ['Power Switch', 'Slide/rocker switch in battery + line to L298N 12V & regulator.', '', () => 'ON'],
  reg5v: ['5V Voltage Regulator (L7805CV)', 'TO-220 5V linear regulator holding 5.0 V supply steady for ESP32 & sensors as battery discharges.', '', () => est ? '5.00 V (standby)' : '5.00 V regulated'],
  hc05: ['Bluetooth Module (HC-05 / HC-06)', 'Wireless Bluetooth UART transceiver (VCC 5V, 3.3V TXD/RXD) for phone/app driving in Manual mode.', 'HC-05 Bluetooth', () => mode === 'man' ? 'ACTIVE (Manual / App control)' : 'STANDBY (paired)'],
  div: ['Echo Voltage Dividers', 'R1 1 kΩ / R2 2 kΩ: 5 V → 3.33 V. Present only if "Dividers fitted" is ticked.', '', () => HW.div ? 'fitted' : 'MISSING']
};

let sel = 'esp32';
const sl = id => {
  const q = SN[id];
  if (!q) return '';
  return q.ok
    ? `${q.cm.toFixed(1)} cm @ ${(q.ang / D).toFixed(0)}° · echo ${q.us.toFixed(0)} µs`
    : '<span class=err>FAULT / no echo</span>';
};

const TABS = ['Dash', 'Data', 'Parts', 'Pins', 'Code', 'Tests', 'Log'];
$('#tabs').innerHTML = TABS.map(t => `<button data-t="${t}">${t}</button>`).join('');
$('#body').innerHTML = TABS.map(t => `<div class="sec" id="s_${t}"></div>`).join('');

let cur = 'Dash';
function tab(t) {
  document.querySelectorAll('#tabs button').forEach(b => b.classList.toggle('on', b.dataset.t === t));
  document.querySelectorAll('.sec').forEach(s => s.classList.toggle('on', s.id === 's_' + t));
  cur = t;
  draw();
  if (t === 'Data' && typeof window.renderDataScience === 'function' && DS) {
    const ents = curScenario === 'city' && typeof window.getCityEntities === 'function' ? window.getCityEntities() : [];
        window.renderDataScience(DS, S, OBS, P, obsWalls, curScenario === 'city' ? 15 : 2, ents);
  }
}
$('#tabs').onclick = e => e.target.dataset.t && tab(e.target.dataset.t);

const pinTable = ps => `<table><tr><th>Component</th><th>Pin</th><th>GPIO</th><th>Type</th></tr>${ps.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td><td>${r[2]}</td><td>${r[3]}</td></tr>`).join('')}</table>`;

function dashRowsHtml() {
  const tlCol = TL_AHEAD.state === 'RED' ? 'err' : TL_AHEAD.state === 'YELLOW' ? 'warn' : TL_AHEAD.state === 'GREEN' ? 'ok' : 'k';
  const tlText = TL_AHEAD.state === 'NONE' ? 'none ahead' : `<span class=${tlCol}>${TL_AHEAD.state}</span> (${TL_AHEAD.dist.toFixed(1)} m)${optTrafficStop ? '' : ' [ignored]'}`;
  const lnText = `L:${LINE.l} C:${LINE.c} R:${LINE.r} · ${LINE.onLine ? '<span class=ok>ON LINE</span>' : '<span class=k>off</span>'}`;
  const ldrText = `${LIGHT_PCT}% · ${LIGHT_PCT < 35 ? '<span class=warn>NIGHT (lights ON)</span>' : '<span class=ok>DAY</span>'}`;
  return [
    ['Front (Servo US)', `${SCAN.front.toFixed(1)} cm · ${sl('sf')}`],
    ['Left (Side US)', `${SCAN.left.toFixed(1)} cm · ${sl('sl')}`],
    ['Right (Side US)', `${SCAN.right.toFixed(1)} cm · ${sl('sr')}`],
    ['Rear (Servo US)', `${SCAN.rear.toFixed(1)} cm · ${sl('sb')}`],
    ['Servo F / R', `${(SN.sf.ang / D).toFixed(0)}° (${SERVO_CTRL.sf.mode}) / ${(SN.sb.ang / D).toFixed(0)}° (${SERVO_CTRL.sb.mode})`],
    ['Direction', `<b>${S.dirStr || 'STOP'}</b>`],
    ['Angle (Heading/Steer)', `${(S.headDeg || 0).toFixed(0)}° hdg · ${(S.steerDeg || 0).toFixed(0)}° steer`],
    ['Speed &amp; Accel', `<b>${Math.round(Math.abs(S.v || 0) * 100)} / ${maxSpeedLimit} cm/s</b> (${(S.v || 0).toFixed(2)} m/s · ${(S.accel || 0) >= 0 ? '+' : ''}${Math.round((S.accel || 0) * 100)} cm/s²)`],
    ['Motor PWM (L / R · 0–1)', `<b>${(Math.abs(S.pl || 0) / 255).toFixed(2)} / ${(Math.abs(S.pr || 0) / 255).toFixed(2)}</b> · dir ${S.pl < 0 ? 'REV' : S.pl > 0 ? 'FWD' : 'STOP'} / ${S.pr < 0 ? 'REV' : S.pr > 0 ? 'FWD' : 'STOP'}`],
    ['Line Track (IR)', lnText],
    ['Light Sensor (LDR)', ldrText],
    ['Traffic Light', tlText],
    ['Battery (model)', `${(6 + 2.4 * S.soc).toFixed(2)} V`],
    ['Position', `${S.x.toFixed(2)}, ${S.z.toFixed(2)} m`],
    ['Mode', mode + (est ? ' (E-STOP)' : '')],
    ['Collisions', `${S.col}${S.inCol ? ' <span class=err>● contact</span>' : ''}`],
    ['Buzzer', buzzState === 'off' ? (buzzMuted ? 'muted (off)' : 'off') : `<span class=${buzzState.includes('ALARM') ? 'err' : 'warn'}>${buzzMuted ? '🔇 ' : '🔊 '}${buzzState}${buzzMuted ? ' [muted]' : ''} (${buzzMinCm.toFixed(0)} cm)</span>`],
    ['YOLO Vision', yoloOn ? `${DET.boxes.length} obj · L:${DET.leftFree.toFixed(1)} C:${DET.centerFree.toFixed(1)} R:${DET.rightFree.toFixed(1)}m (${DET.inferMs.toFixed(1)}ms)` : '<span class=k>disabled</span>'],
    ['Decision', S.dec],
    ['Sim time', S.t.toFixed(1) + ' s']
  ].map(a => `<tr><td class=k>${a[0]}</td><td>${a[1]}</td></tr>`).join('');
}

function setMaxSpeedLimit(val) {
  maxSpeedLimit = Math.max(20, Math.min(120, Math.round(+val || 70)));
  const selEl = $('#maxSpdSel');
  if (selEl && [...selEl.options].some(o => +o.value === maxSpeedLimit)) selEl.value = String(maxSpeedLimit);
  const rng = $('#spdLimRng'), lb = $('#lbl_spdLim');
  if (rng && document.activeElement !== rng) rng.value = maxSpeedLimit;
  if (lb) lb.textContent = `${maxSpeedLimit} cm/s`;
  document.querySelectorAll('.spdPreBtn').forEach(b => b.classList.toggle('on', +b.dataset.lim === maxSpeedLimit));
}

function buildDashDom(e) {
  const mkServoRow = (id, label) => {
    const scCtrl = SERVO_CTRL[id];
    const ang = Math.round(SN[id].ang / D);
    return `<div style="margin:4px 0;padding:4px 6px;border:1px solid #232d3b;border-radius:4px">
      <div class=row style="justify-content:space-between;margin:0 0 3px">
        <span><b>${label}</b> <span id="lbl_${id}" class=ok>${ang}°</span></span>
        <span>
          <button id="svAuto_${id}" class="${scCtrl.mode === 'auto' ? 'on' : ''}">Auto Sweep</button>
          <button id="svHold_${id}" class="${scCtrl.mode === 'manual' ? 'on' : ''}">Hold</button>
          <button id="svCtr_${id}">0°</button>
        </span>
      </div>
      <input type=range id="svRng_${id}" min=-90 max=90 step=1 value=${scCtrl.targetDeg} style="width:100%">
    </div>`;
  };
  e.innerHTML = `<table id="dashTbl">${dashRowsHtml()}</table>
  <div id="spdLimitCard" class="card" style="margin-top:8px">
    <div class=row style="justify-content:space-between;margin:0 0 4px">
      <span><b>Speed Limit (0 → Max)</b></span>
      <span id="lbl_spdLim" class=ok>${maxSpeedLimit} cm/s</span>
    </div>
    <div class=row style="gap:4px;flex-wrap:wrap;margin:0 0 4px">
      ${[50, 60, 70, 80, 90, 100, 120].map(v => `<button class="spdPreBtn${v === maxSpeedLimit ? ' on' : ''}" data-lim="${v}">${v}</button>`).join('')}
    </div>
    <input type=range id="spdLimRng" min=20 max=120 step=5 value=${maxSpeedLimit} style="width:100%">
  </div>
  <div id="servoCtrl" class="card" style="margin-top:8px">
    <h4 style="margin:0 0 4px">SG90 Servo Control (Front &amp; Rear)</h4>
    ${mkServoRow('sf', 'Front Servo')}
    ${mkServoRow('sb', 'Rear Servo')}
    <div class=row style="margin-top:6px">
      <label>Sensor fault: <select id=fs><option value="">none</option><option value=sf>front</option><option value=sb>rear</option></select></label>
      <button id="btnTlCycle">🚦 Switch Traffic Light</button>
    </div>
  </div>`;
  e.querySelectorAll('.spdPreBtn').forEach(b => b.onclick = () => {
    setMaxSpeedLimit(+b.dataset.lim);
    lg(S.t, `Max speed limit set to ${maxSpeedLimit} cm/s`);
  });
  const spdRng = $('#spdLimRng');
  if (spdRng) spdRng.oninput = () => setMaxSpeedLimit(+spdRng.value);
  for (const id of ['sf', 'sb']) {
    const r = $(`#svRng_${id}`), bA = $(`#svAuto_${id}`), bH = $(`#svHold_${id}`), bC = $(`#svCtr_${id}`);
    bA.onclick = () => { SERVO_CTRL[id].mode = 'auto'; bA.classList.add('on'); bH.classList.remove('on'); };
    bH.onclick = () => {
      SERVO_CTRL[id].mode = 'manual';
      SERVO_CTRL[id].targetDeg = Math.round(SN[id].ang / D);
      r.value = SERVO_CTRL[id].targetDeg;
      bH.classList.add('on'); bA.classList.remove('on');
    };
    bC.onclick = () => { SERVO_CTRL[id].mode = 'manual'; SERVO_CTRL[id].targetDeg = 0; r.value = 0; bH.classList.add('on'); bA.classList.remove('on'); };
    r.oninput = () => { SERVO_CTRL[id].mode = 'manual'; SERVO_CTRL[id].targetDeg = +r.value; bH.classList.add('on'); bA.classList.remove('on'); };
  }
  const f = $('#fs');
  if (f) { f.value = FAIL; f.onchange = () => { FAIL = f.value; lg(S.t, 'Sensor fault injected: ' + (FAIL || 'none'), 'val'); }; }
  const tlBtn = $('#btnTlCycle');
  if (tlBtn) tlBtn.onclick = () => { if (typeof window.cycleTrafficLight === 'function') window.cycleTrafficLight(); sense(); };
}

function draw() {
  try {
    const e = $('#s_' + cur);
    if (!e) return;
    if (cur === 'Dash') {
      const tbl = $('#dashTbl');
      if (!tbl) buildDashDom(e);
      else {
        tbl.innerHTML = dashRowsHtml();
        for (const id of ['sf', 'sb']) {
          const lb = $(`#lbl_${id}`), rng = $(`#svRng_${id}`);
          if (lb) lb.textContent = `${Math.round(SN[id].ang / D)}° (${SERVO_CTRL[id].mode})`;
          if (rng && SERVO_CTRL[id].mode === 'auto' && document.activeElement !== rng) {
            rng.value = Math.round(SN[id].ang / D);
          }
        }
      }
    } else if (cur === 'Parts') {
      const opts = Object.keys(INFO).map(k => `<option value="${k}"${k === sel ? ' selected' : ''}>${INFO[k][0]}</option>`).join('');
      const picker = `<div class=row><label>Part: <select id="partSel">${opts}</select></label></div>`;
      if (typeof sel === 'string' && sel.startsWith('wire:')) {
        const w = WI[+sel.slice(5)];
        e.innerHTML = picker + (w
          ? `<b>Wire</b><p>${w.info()}</p>`
          : '<b>Wire</b><p class=k>No wire data available.</p>');
      } else {
        const entry = INFO[sel] || INFO.esp32;
        const [n, d, pf, lv] = entry;
        e.innerHTML = picker + `<b>${n}</b><p>${d}</p><p><span class=k>Live:</span> <span id="partLive">${lv()}</span></p>${pf ? pinTable(PINS.filter(r => r[0].startsWith(pf))) : sel === 'esp32' ? pinTable(PINS) : ''}<p class=k>Specs are typical datasheet values.</p>`;
      }
      const ps = $('#partSel');
      if (ps) ps.onchange = () => { sel = ps.value; draw(); };
    } else if (cur === 'Pins') {
      e.innerHTML = `<div class=row><label><input type=checkbox id=hd ${HW.div ? 'checked' : ''}> Dividers fitted</label><label><input type=checkbox id=hg ${HW.gnd ? 'checked' : ''}> Common GND</label></div>
      <table><tr><th>Component</th><th>Pin</th><th>GPIO</th><th>Type</th></tr>${PINS.map((r, i) => `<tr><td>${r[0]}</td><td>${r[1]}</td><td><input type=number data-i=${i} value=${r[2]}></td><td>${r[3]}</td></tr>`).join('')}</table>`;
      e.querySelectorAll('input[data-i]').forEach(i => i.onchange = () => { PINS[+i.dataset.i][2] = +i.value; revalidate(); });
      $('#hd').onchange = ev => { HW.div = ev.target.checked; revalidate(); };
      $('#hg').onchange = ev => { HW.gnd = ev.target.checked; revalidate(); };
    }
  } catch (err) {
    console.error('UI draw error:', err);
  }
}

function revalidate() {
  VAL = validate();
  lg(S.t, `Config changed: ${VAL.filter(v => v.l === 'err').length} errors`, 'val');
  VAL.forEach(v => lg(S.t, v.m, 'val'));
  draw();
  if (typeof window.renderWiring === 'function') window.renderWiring(PINS, HW, VAL, pin);
}

/* ===== STATIC TABS: CODE, TESTS (+ OBSTACLE EDITOR), LOG ===== */
$('#s_Code').innerHTML = `<div class=row>${Object.keys(P).map(k => `<label>${k} <input type=number id=p_${k} value=${P[k]}></label>`).join('')}</div>
<textarea id=src spellcheck=false></textarea>
<div class=row><button id=ap>Apply &amp; validate</button><button id=df>Reset default</button></div>
<div id=ce></div>
<p class=k>sweep (°) and servoDps (°/s) directly drive the front/rear SG90 servos. Below 45° sweep, left/right side readings stop updating.</p>`;

$('#s_Tests').innerHTML = `
<div class=card>
  <h4>Scenarios &amp; Benchmark</h4>
  <div class=row><select id=scs>${Object.keys(SC).map(k => `<option>${k}</option>`).join('')}</select><label>seed <input type=number id=seed value=7></label><label>duration s <input type=number id=dur value=45></label></div>
  <div class=row><button id=go>Load &amp; start test</button></div>
  <div id=res></div>
</div>
<div class=card>
  <h4>Obstacle Editor</h4>
  <div class=row><label>W (cm) <input type=number id=ow value=30 min=5 max=200></label><label>D (cm) <input type=number id=od value=30 min=5 max=200></label></div>
  <div class=row><button id=tapObs>📍 Tap floor to place</button><button id=addFront>+ Add in front of robot</button></div>
  <div id=obsTbl></div>
</div>
<div class=card>
  <h4>CSV Export</h4>
  <textarea id=csv readonly style="height:82px"></textarea>
  <div class=row><button id=mk>Build CSV</button></div>
</div>`;

$('#s_Log').innerHTML = `<div class=row><select id=lf><option value="">all</option><option>ctl</option><option>col</option><option>val</option></select><label><input type=checkbox id=ser> Serial (simulated)</label></div><pre id=lp></pre>`;

$('#s_Data').innerHTML = `
<div id="ds_kpi" class="kpi-grid"></div>
<div class="card">
  <h4>Telemetry Time-Series</h4>
  <canvas id="ds_ts" class="ds-cv" width="368" height="125"></canvas>
</div>
<div class="card">
  <h4>Motor PWM History (duty cycle 0.00 to 1.00)</h4>
  <canvas id="ds_pwm" class="ds-cv" width="368" height="125"></canvas>
</div>
<div class="card">
  <h4>Spatial Map (Trajectory + Hit Cloud)</h4>
  <canvas id="ds_map" class="ds-cv" width="368" height="215"></canvas>
</div>
<div class="card">
  <h4>AI Decisions &amp; YOLO Detections</h4>
  <canvas id="ds_bar" class="ds-cv" width="368" height="110"></canvas>
</div>
<div class="row">
  <button id="dsJson">Export JSON Metrics</button>
  <button id="dsCsv">Preview Dataset CSV</button>
</div>
<pre id="dsOut" style="max-height:95px;margin-top:6px"></pre>`;

$('#dsJson').onclick = () => {
  if (!DS) return;
  const payload = {
    simTime_s: +S.t.toFixed(2),
    distance_m: +S.dist.toFixed(3),
    collisions: S.col,
    meanSpeed_mps: S.t > .1 ? +(S.vs / S.t).toFixed(3) : 0,
    motorPwm: {
      currentLeft: +((Math.abs(S.pl || 0) / 255).toFixed(3)),
      currentRight: +((Math.abs(S.pr || 0) / 255).toFixed(3)),
      leftDirection: S.pl < 0 ? 'reverse' : S.pl > 0 ? 'forward' : 'stop',
      rightDirection: S.pr < 0 ? 'reverse' : S.pr > 0 ? 'forward' : 'stop',
      meanLeft: DS.pwmStats.n ? +(DS.pwmStats.lSum / DS.pwmStats.n).toFixed(3) : 0,
      meanRight: DS.pwmStats.n ? +(DS.pwmStats.rSum / DS.pwmStats.n).toFixed(3) : 0,
      peak: +DS.pwmStats.peak.toFixed(3),
      samples: DS.pwmStats.n
    },
    yoloDetections: DS.confN,
    yoloAvgConfidence: DS.confN ? +(DS.confSum / DS.confN).toFixed(3) : 0,
    yoloMeanLatency_ms: DS.inferN ? +(DS.inferSum / DS.inferN).toFixed(2) : 0,
    classCounts: DS.clsCounts,
    decisionCounts: DS.decCounts
  };
  $('#dsOut').textContent = JSON.stringify(payload, null, 2);
};
$('#dsCsv').onclick = () => {
  if (!DS) return;
  const hdr = 't,front_cm,vis_center_cm,min_obs_cm,speed_cms,accel_mps2,pwm_left_0_to_1,pwm_right_0_to_1,left_direction,right_direction,steer_deg,yolo_det,yolo_conf,col\n';
  $('#dsOut').textContent = hdr + DS.hist.slice(-15).map(h =>
    [h.t.toFixed(2), h.front.toFixed(1), h.vis.toFixed(1), h.minObs.toFixed(1), h.spd.toFixed(1), h.acc.toFixed(2), h.pwmL.toFixed(3), h.pwmR.toFixed(3), h.pwmLDir < 0 ? 'reverse' : h.pwmLDir > 0 ? 'forward' : 'stop', h.pwmRDir < 0 ? 'reverse' : h.pwmRDir > 0 ? 'forward' : 'stop', h.steer.toFixed(1), h.det, h.conf.toFixed(2), h.col].join(',')
  ).join('\n');
};

function drawObsTable() {
  const box = $('#obsTbl');
  if (!box) return;
  const list = OBS.slice(4);
  if (!list.length) {
    box.innerHTML = '<p class=k style="margin:4px 0">No obstacles in arena.</p>';
    return;
  }
  box.innerHTML = `<table>
    <tr><th>#</th><th>x (m)</th><th>z (m)</th><th>W cm</th><th>D cm</th><th></th></tr>
    ${list.map((o, idx) => {
      const realIdx = idx + 4;
      return `<tr>
        <td class=k>${idx + 1}</td>
        <td><input type=number step=0.05 data-oi=${realIdx} data-f=x value=${o.x.toFixed(2)} style="width:54px"></td>
        <td><input type=number step=0.05 data-oi=${realIdx} data-f=z value=${o.z.toFixed(2)} style="width:54px"></td>
        <td><input type=number step=5 min=5 max=200 data-oi=${realIdx} data-f=w value=${Math.round(o.w * 100)} style="width:52px"></td>
        <td><input type=number step=5 min=5 max=200 data-oi=${realIdx} data-f=d value=${Math.round(o.d * 100)} style="width:52px"></td>
        <td><button data-odel=${realIdx} title="Delete obstacle" style="padding:2px 6px">✕</button></td>
      </tr>`;
    }).join('')}
  </table>`;

  box.querySelectorAll('input[data-oi]').forEach(inp => {
    inp.onchange = () => {
      const o = OBS[+inp.dataset.oi];
      if (!o) return;
      const val = +inp.value;
      const f = inp.dataset.f;
      if (f === 'x' || f === 'z') o[f] = Math.max(-1.9, Math.min(1.9, val));
      else o[f] = Math.max(.05, Math.min(2.0, val / 100));
      buildObs();
    };
  });
  box.querySelectorAll('button[data-odel]').forEach(btn => {
    btn.onclick = () => {
      OBS.splice(+btn.dataset.odel, 1);
      buildObs();
      drawObsTable();
    };
  });
}

$('#tapObs').onclick = () => {
  tapMode = !tapMode;
  goalPlacement = false;
  $('#goalBtn').classList.remove('on');
  $('#tapObs').classList.toggle('on', tapMode);
  cv.classList.toggle('placing', tapMode);
};

$('#addFront').onclick = () => {
  addObstacleAt(S.x + .6 * Math.cos(S.th), S.z - .6 * Math.sin(S.th));
};

$('#src').value = DEF;
compile(DEF);
$('#ap').onclick = () => {
  for (const k in P) P[k] = +$('#p_' + k).value;
  compile($('#src').value);
  $('#ce').innerHTML = CTLERR
    ? `<div class=err>✖ ${CTLERR}</div>`
    : '<div class=ok>✔ Compiled; applied to simulation</div>';
  lg(S.t, CTLERR ? 'Controller error: ' + CTLERR : 'Controller updated', 'val');
  cst = { until: 0, revUntil: 0, dir: 1, turning: 0, turnAt: 0 };
  if (typeof window.createDSStore === 'function') DS = window.createDSStore();
};
$('#df').onclick = () => { $('#src').value = DEF; $('#ap').onclick(); };
$('#go').onclick = () => { setMode('test'); load($('#scs').value); running = true; $('#run').textContent = '⏸ Pause'; };
$('#mk').onclick = () => {
  $('#csv').value = 't,front_cm,left_cm,right_cm,rear_cm,servoF_deg,servoR_deg,pwmL,pwmR,x_m,z_m,heading_deg,decision,collision\n' + SAMP.join('\n');
};

function setMode(m) {
  mode = m;
  if (m === 'auto') cst = { until: 0, revUntil: 0, dir: 1, turning: 0, turnAt: 0 };
  for (const k of ['auto', 'man', 'test']) $('#m_' + k).classList.toggle('on', k === m);
}
$('#m_auto').onclick = () => setMode('auto');
$('#m_man').onclick = () => setMode('man');
$('#m_test').onclick = () => { setMode('test'); load($('#scs').value); };
$('#run').onclick = () => { running = !running; $('#run').textContent = running ? '⏸ Pause' : '▶ Run'; };
$('#bzMute').onclick = () => {
  ensureAudio();
  buzzMuted = !buzzMuted;
  $('#bzMute').classList.toggle('on', !buzzMuted);
  $('#bzMute').textContent = buzzMuted ? '🔇 Muted' : '🔊 Buzzer';
  if (buzzGain && audioCtx) buzzGain.gain.setTargetAtTime(0, audioCtx.currentTime, 0.01);
  draw();
};
$('#rst').onclick = () => { est = false; $('#es').textContent = 'E-STOP'; load(mode === 'test' ? $('#scs').value : 'city'); running = true; $('#run').textContent = '⏸ Pause'; };
$('#es').onclick = () => {
  est = !est;
  $('#es').textContent = est ? 'RELEASE' : 'E-STOP';
  if (est) { M.es = S.t; lg(S.t, 'EMERGENCY STOP pressed'); }
  else lg(S.t, 'E-stop released');
};

/* Top Bar Page Switcher: 3D Lab vs Wiring */
function setView(v) {
  activeView = v;
  $('#v_lab').classList.toggle('on', v === 'lab');
  $('#v_wire').classList.toggle('on', v === 'wire');
  $('#main').classList.toggle('hidden', v !== 'lab');
  $('#wiringPage').classList.toggle('hidden', v !== 'wire');
  if (typeof window.setWiringActive === 'function') window.setWiringActive(v === 'wire');
  if (v === 'wire' && typeof window.renderWiring === 'function') {
    window.renderWiring(PINS, HW, VAL, pin);
  } else if (v === 'lab') {
    rs();
  }
}
$('#v_lab').onclick = () => setView('lab');
$('#v_wire').onclick = () => setView('wire');
$('#routeSelect').value = activeRoute;
$('#routeSelect').onchange = e => {
  if (currentGoal) clearGoal();
  activeRoute = e.target.value;
  lg(S.t, `Autonomous route set to ${e.target.selectedOptions[0].text}`);
};
$('#goalBtn').onclick = () => {
  goalPlacement = !goalPlacement;
  tapMode = false;
  $('#tapObs').classList.remove('on');
  $('#goalBtn').classList.toggle('on', goalPlacement);
  cv.classList.toggle('placing', goalPlacement);
};
$('#clearGoalBtn').onclick = () => {
  clearGoal();
  lg(S.t, 'Goal cleared');
};

/* Camera view presets & toggles */
document.querySelectorAll('[data-v]').forEach(b => b.onclick = () => {
  detectionView = false;
  $('#view').classList.remove('detecting');
  $('#camPerspective').classList.remove('on');
  const v = views[b.dataset.v];
  C.az = v[0]; C.el = v[1]; C.r = b.dataset.v === 'p' ? 4.2 : 3.6;
});
$('#camPerspective').onclick = () => {
  detectionView = !detectionView;
  $('#view').classList.toggle('detecting', detectionView);
  $('#camPerspective').classList.toggle('on', detectionView);
};

/* Manual D-Pad: hold-to-move */
function stopManual() {
  man = 's';
  document.querySelectorAll('#dp button.held').forEach(b => b.classList.remove('held'));
}
document.querySelectorAll('#dp button[data-d]').forEach(b => {
  const dir = b.dataset.d;
  b.addEventListener('pointerdown', e => {
    e.preventDefault();
    heldKeys.clear();
    manualL = manualR = 0;
    if (mode !== 'man') setMode('man');
    man = dir;
    document.querySelectorAll('#dp button.held').forEach(x => x.classList.remove('held'));
    if (dir !== 's') b.classList.add('held');
  });
  b.addEventListener('pointerleave', () => {
    if (man === dir) stopManual();
  });
  b.addEventListener('contextmenu', e => e.preventDefault());
});
window.addEventListener('pointerup', stopManual);
window.addEventListener('pointercancel', stopManual);
window.addEventListener('blur', stopManual);

const KM = {
  ArrowUp: 'f', KeyW: 'f', w: 'f', W: 'f',
  ArrowDown: 'b', KeyS: 'b', s: 'b', S: 'b',
  ArrowLeft: 'l', KeyA: 'l', a: 'l', A: 'l',
  ArrowRight: 'r', KeyD: 'r', d: 'r', D: 'r'
};
const heldKeys = new Set();
function syncKeyboardMove() {
  const directions = new Set(Array.from(heldKeys, key => KM[key]).filter(Boolean));
  const forward = Number(directions.has('f')) - Number(directions.has('b'));
  const turn = Number(directions.has('l')) - Number(directions.has('r'));
  const left = forward - turn * 0.75;
  const right = forward + turn * 0.75;
  const scale = Math.max(1, Math.abs(left), Math.abs(right));
  man = directions.size ? Array.from(directions).join('+') : 's';
  if (mode !== 'man') setMode('man');
  document.querySelectorAll('#dp button.held').forEach(b => b.classList.remove('held'));
  for (const dir of directions) {
    const btn = document.querySelector(`#dp button[data-d="${dir}"]`);
    if (btn) btn.classList.add('held');
  }
  manualL = left / scale;
  manualR = right / scale;
}
addEventListener('keydown', e => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (/INPUT|TEXTAREA|SELECT/.test(e.target.tagName)) return;
  const keyId = KM[e.code] ? e.code : (KM[e.key] ? e.key : null);
  if (!keyId) return;
  e.preventDefault();
  heldKeys.add(keyId);
  syncKeyboardMove();
});
addEventListener('keyup', e => {
  const codeRemoved = heldKeys.delete(e.code);
  const keyRemoved = heldKeys.delete(e.key);
  if (codeRemoved || keyRemoved) syncKeyboardMove();
});
window.addEventListener('blur', () => { heldKeys.clear(); stopManual(); });

const tg = (id, fn) => {
  $(id).onclick = () => {
    $(id).classList.toggle('on');
    fn($(id).classList.contains('on'));
  };
};
tg('#fol', v => C.fol = v);
tg('#tw', v => wg.visible = v);
tg('#tr', v => rayL.visible = v);
tg('#tg', v => grid.visible = v);
tg('#tc', v => { camOn = v; $('#camBox').classList.toggle('off', !v); });
tg('#ty', v => { yoloOn = v; });
if ($('#maxSpdSel')) {
  $('#maxSpdSel').value = String(maxSpeedLimit);
  $('#maxSpdSel').onchange = ev => {
    setMaxSpeedLimit(+ev.target.value);
    lg(S.t, `Max speed limit set to ${maxSpeedLimit} cm/s`);
  };
}
if ($('#tgTraffic')) tg('#tgTraffic', v => { optTrafficStop = v; lg(S.t, 'Traffic Light Stop: ' + (v ? 'ON' : 'OFF')); });
if ($('#tgLine')) tg('#tgLine', v => { optLineFollow = v; $('#tgLine').textContent = v ? '🛣️ Line: ON' : '🛣️ Line Follow'; lg(S.t, 'Line Follow: ' + (v ? 'ON' : 'OFF')); });
if ($('#tgDay')) tg('#tgDay', v => {
  isDay = v;
  $('#tgDay').textContent = v ? '☀️ Day' : '🌙 Night';
  sc.background.setHex(v ? 0x263447 : 0x090d16);
  if (typeof window.setDayNight === 'function') window.setDayNight(v);
  LIGHT_PCT = typeof window.getAmbientLightPct === 'function' ? window.getAmbientLightPct() : (v ? 88 : 14);
  lg(S.t, `Light Sensor LDR: ${LIGHT_PCT}% (${v ? 'DAY' : 'NIGHT'})`);
});

function syncRobotCam(aspect = 246 / 152) {
  if (!S) return;
  const fx = Math.cos(S.th), fz = -Math.sin(S.th);
  const rx = Math.sin(S.th), rz = Math.cos(S.th);
  const cx = S.x + fx * .128 + rx * .055;
  const cz = S.z + fz * .128 + rz * .055;
  robotCam.position.set(cx, .122, cz);
  robotCam.lookAt(cx + fx * .8, .06, cz + fz * .8);
  robotCam.aspect = aspect;
  robotCam.updateProjectionMatrix();
}

function drawTests() {
  const r = M.res;
  $('#res').innerHTML = r
    ? `<table><tr><td>Result</td><td class=${r.ok ? 'ok' : 'err'}>${r.ok ? 'PASS' : 'FAIL'}</td></tr><tr><td>Collisions</td><td>${r.col}</td></tr><tr><td>Distance</td><td>${r.dist.toFixed(2)} m</td></tr><tr><td>Avg speed</td><td>${r.avg.toFixed(3)} m/s</td></tr><tr><td>Min front reading</td><td>${r.minF.toFixed(1)} cm</td></tr><tr><td>Avoidance turns</td><td>${r.turns}</td></tr><tr><td>E-stop response</td><td>${r.es ? r.es.toFixed(0) + ' ms' : 'not tested'}</td></tr></table>`
    : (mode === 'test' ? 'Running… ' + S.t.toFixed(0) + ' s' : '');
}
function drawLog() {
  const f = $('#lf').value, s = $('#ser').checked;
  $('#lp').textContent = s
    ? SER.slice(-60).join('\n')
    : LOG.filter(l => !f || l.ty === f).slice(-80).map(l => `[${l.t.toFixed(2)}s] ${l.m}`).join('\n');
}

function rs() {
  const w = $('#view').clientWidth, h = $('#view').clientHeight;
  if (w <= 0 || h <= 0) return;
  R.setSize(w, h, false);
  cam.aspect = w / h;
  cam.updateProjectionMatrix();
}
addEventListener('resize', () => {
  rs();
  if (typeof window.resizeWiring === 'function') window.resizeWiring();
});

/* ===== MAIN LOOP ===== */
if (typeof window.initCityScene === 'function') window.initCityScene(sc, hemiLight, dl);
sc.background.setHex(0x263447);
grid.visible = false;
if ($('#tg')) $('#tg').classList.remove('on');
let last = performance.now(), acc = 0, ui = 0, speedUi = 0;
load('city');
tab('Dash');
rs();

function frame(now) {
  const dt = Math.min(.1, (now - last) / 1e3);
  last = now;
  if (running) {
    acc += dt * (+$('#spd').value);
    while (acc >= DT) { step(); acc -= DT; }
  }

  // Proximity Buzzer logic (Active Buzzer + Mute option)
  {
    const bzOk = !VAL.some(v => v.l === 'err' && (v.c === 'Buzzer' || v.c === '*'));
    buzzMinCm = Math.min(SN.sf.ok ? SN.sf.cm : 800, SN.sb.ok ? SN.sb.cm : 800, SN.sl.ok ? SN.sl.cm : 800, SN.sr.ok ? SN.sr.cm : 800, SCAN.front, SCAN.rear);
    let tone = false;
    if (!running || est || !bzOk) {
      buzzState = bzOk ? 'off' : 'FAULT';
    } else if (S.inCol || buzzMinCm <= 12) {
      tone = true;
      buzzState = 'ALARM (contact)';
    } else if (buzzMinCm < P.stop) {
      tone = (now % 220) < 110;
      buzzState = 'ALARM (fast)';
    } else if (buzzMinCm < P.stop + 15) {
      tone = (now % 520) < 150;
      buzzState = 'WARN (beep)';
    } else {
      buzzState = 'off';
    }
    buzzOn = tone;
    if (buzzCap) {
      buzzCap.material.color.setHex(buzzOn ? 0xff4040 : 0x333333);
      buzzCap.material.emissive.setHex(buzzOn ? 0xd01010 : 0x000000);
    }
    if (buzzGain && audioCtx) {
      const target = (buzzOn && !buzzMuted) ? 0.045 : 0;
      buzzGain.gain.setTargetAtTime(target, audioCtx.currentTime, 0.01);
    }
  }

  if (activeView === 'lab') {
    robot.position.set(S.x, 0, S.z);
    robot.rotation.y = S.th;

    // Spin wheels proportionally to left/right wheel velocity
    const stepDt = running ? dt * (+$('#spd').value) : 0;
    const dL = (S.vl / .033) * stepDt;
    const dR = (S.vr / .033) * stepDt;
    wh.forEach(w => w.mesh.rotateY(w.side === 'l' ? -dL : -dR));

    // Rotate 3D servo + HC-SR04 heads
    SN.sf.head.rotation.y = SN.sf.off + SN.sf.ang;
    SN.sb.head.rotation.y = SN.sb.off + SN.sb.ang;

    // Update 3-Ch IR Line Track dots & Night Headlights from LDR
    const bits = [LINE.l, LINE.c, LINE.r];
    irDots.forEach((m, idx) => {
      m.material.color.setHex(bits[idx] ? 0xef4444 : 0x38bdf8);
      m.material.emissive.setHex(bits[idx] ? 0xdc2626 : 0x0284c7);
      m.material.emissiveIntensity = bits[idx] ? 1.8 : 0.35;
    });
    const darkOn = LIGHT_PCT < 35;
    headMats.forEach(hm => { hm.emissiveIntensity = darkOn ? 1.9 : 0.15; });
    headCones.forEach(cn => { cn.visible = darkOn; });
    if (typeof headGlow !== 'undefined') headGlow.intensity = darkOn ? 1.4 : 0;

    OBS.forEach((o, i) => obsM[i] && obsM[i].position.set(o.x, i < 4 ? (curScenario === 'city' ? .04 : .15) : .1, o.z));

    const pts = [];
    if (rayL.visible) {
      const fx = Math.cos(S.th), fz = -Math.sin(S.th);
      const lx = -Math.sin(S.th), lz = -Math.cos(S.th);
      for (const id in SN) {
        const q = SN[id];
        const baseAn = S.th + q.off + q.ang;
        const sx = S.x + fx * q.a + lx * q.b + Math.cos(baseAn) * (q.tip || 0);
        const sz = S.z + fz * q.a + lz * q.b - Math.sin(baseAn) * (q.tip || 0);
        const ry = q.ry || .085;
        for (let i = -2; i <= 2; i++) {
          const an = baseAn + i * .175;
          const d = Math.max(0.05, Math.min(q.hit - (q.tip || 0), 5.0));
          pts.push(sx, ry, sz, sx + Math.cos(an) * d, ry, sz - Math.sin(an) * d);
        }
      }
    }
    rayL.geometry.setAttribute('position', new T.Float32BufferAttribute(pts, 3));

    setCam();
    const w = $('#view').clientWidth, h = $('#view').clientHeight;
    if (w > 0 && h > 0) {
      R.setScissorTest(false);
      R.setViewport(0, 0, w, h);
      if (detectionView) {
        syncRobotCam(w / h);
        R.render(sc, robotCam);
        const cityEnts = curScenario === 'city' && typeof window.getCityEntities === 'function' ? window.getCityEntities() : [];
        if (typeof window.runYoloDetector === 'function') DET = window.runYoloDetector(robotCam, OBS, cityEnts, S, ray, yoloOn);
        if (typeof window.drawYoloOverlay === 'function') window.drawYoloOverlay(DET, yoloOn, true);
      } else {
        R.render(sc, cam);
      }

      // Render live ROBOT CAM PIP inside #camView when map view is active.
      if (camOn && !detectionView) {
        const camView = $('#camView');
        const cvR = cv.getBoundingClientRect();
        const pvR = camView.getBoundingClientRect();
        const vw = Math.round(pvR.width), vh = Math.round(pvR.height);
        if (vw > 0 && vh > 0) {
          const vx = Math.round(pvR.left - cvR.left);
          const vy = Math.round(cvR.bottom - pvR.bottom);
          syncRobotCam(vw / vh);

          R.setScissorTest(true);
          R.setViewport(vx, vy, vw, vh);
          R.setScissor(vx, vy, vw, vh);
          R.render(sc, robotCam);
          R.setScissorTest(false);
          R.setViewport(0, 0, w, h);

          const cityEnts = curScenario === 'city' && typeof window.getCityEntities === 'function' ? window.getCityEntities() : [];
          if (typeof window.runYoloDetector === 'function') {
            DET = window.runYoloDetector(robotCam, OBS, cityEnts, S, ray, yoloOn);
          }
          if (typeof window.drawYoloOverlay === 'function') {
            window.drawYoloOverlay(DET, yoloOn, camOn);
          }
        }
      }
    }

    if (now - speedUi > 100) {
      speedUi = now;
      const kmh = Math.abs(S.v || 0) * 3.6;
      const speedValue = $('#speedValue'), speedSub = $('#speedSub'), speedBar = $('#speedBar'), speedGear = $('#speedGear');
      if (speedValue) speedValue.textContent = kmh.toFixed(1);
      if (speedSub) speedSub.textContent = `${Math.abs(S.v || 0).toFixed(2)} m/s · limit ${(maxSpeedLimit / 100 * 3.6).toFixed(1)} km/h`;
      if (speedBar) speedBar.style.width = `${Math.min(100, kmh / Math.max(.1, maxSpeedLimit / 100 * 3.6) * 100)}%`;
      if (speedGear) speedGear.textContent = S.v < -.02 ? 'R' : (Math.abs(S.v) < .02 ? 'N' : (mode === 'man' ? 'M' : 'D'));
    }

    if (now - ui > 200) {
      ui = now;
      if (cur === 'Dash') draw();
      else if (cur === 'Data' && typeof window.renderDataScience === 'function' && DS) {
        const ents = curScenario === 'city' && typeof window.getCityEntities === 'function' ? window.getCityEntities() : [];
    window.renderDataScience(DS, S, OBS, P, obsWalls, curScenario === 'city' ? 15 : 2, ents);
      } else if (cur === 'Parts') {
        const lvEl = $('#partLive'), ent = INFO[sel];
        if (lvEl && ent) lvEl.innerHTML = ent[3]();
        else if (!lvEl) draw();
      }
      if (cur === 'Log') drawLog();
      if (cur === 'Tests') drawTests();
    }
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
