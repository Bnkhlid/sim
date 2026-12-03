const T = THREE, $ = s => document.querySelector(s), D = Math.PI / 180;

/* ===== CENTRAL HARDWARE CONFIG (single source of truth for table, wires, validation, simulation, wiring page) ===== */
const PINS = [
  ['HC-SR04 Front', 'TRIG', 16, 'out'],
  ['HC-SR04 Front', 'ECHO', 34, 'in'],
  ['HC-SR04 Rear',  'TRIG', 4,  'out'],
  ['HC-SR04 Rear',  'ECHO', 36, 'in'],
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
  ['HC-05 Bluetooth', 'RXD', 18, 'out']
];

const HW = { div: true, gnd: true };
const VALID = new Set([0, 2, 4, 5, 12, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35, 36, 39]);
const pin = (c, p) => PINS.find(r => r[0] === c && r[1] === p);

function validate() {
  const v = [], seen = {};
  for (const [c, p, g, ty] of PINS) {
    if (ty !== 'i2c') (seen[g] = seen[g] || []).push({ c, p, lbl: `${c} ${p}` });
    if (g >= 6 && g <= 11) v.push({ l: 'err', c, m: `GPIO${g} (${c} ${p}) is wired to internal SPI flash` });
    else if (!VALID.has(g)) v.push({ l: 'err', c, m: `GPIO${g} (${c} ${p}) does not exist / reserved (UART0)` });
    if (g >= 34 && g <= 39 && ty !== 'in' && ty !== 'i2c') v.push({ l: 'err', c, m: `GPIO${g} is input-only but ${c} ${p} needs an output` });
    if ([0, 2, 12, 15].includes(g)) v.push({ l: 'warn', c: '', m: `GPIO${g} is a strapping pin (${c} ${p}); may affect boot` });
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
const VMAX = .35, TRACK = .19, ACC = 1.2, DT = 1 / 120, RR = .155;
let S, OBS = [], mode = 'auto', running = true, est = false, FAIL = '', man = 's', LOG = [], SER = [], SAMP = [], M = {};
let tapMode = false, camOn = true, yoloOn = true, activeView = 'lab';
let DET = { boxes: [], leftFree: 4, centerFree: 4, rightFree: 4, bestDir: 1, steerBias: 0, movingAhead: false, inferMs: 0 };
let DS = typeof window.createDSStore === 'function' ? window.createDSStore() : null;
let buzzMuted = false, buzzOn = false, buzzState = 'off', buzzMinCm = 400;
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

// Two HC-SR04 sensors mounted on independent sweeping SG90 servos (front & rear)
const SN = {
  sf: { k: 'front', off: 0,       a: .155, b: 0, t: 'HC-SR04 Front', sv: 'Servo Front', ang: 0, dir: 1, head: null },
  sb: { k: 'rear',  off: Math.PI, a: -.155, b: 0, t: 'HC-SR04 Rear',  sv: 'Servo Rear',  ang: 0, dir: 1, head: null }
};

// Cached directional readings derived from sweeping sensors
const SCAN = { front: 400, left: 400, right: 400, rear: 400, leftT: -1, rightT: -1, frontTh: 0 };

const P = { stop: 25, side: 15, speed: 160, turnSpeed: 150, turnMs: 600, sweep: 60, servoDps: 300 };

const DEF = `// JS simulation controller (NOT ESP32 firmware).
// Closed-loop YOLO Open-Path alignment + HC-SR04 fusion (no blind overshooting).
if(st.revUntil>t) return {l:-p.speed*.7, r:-p.speed*.7, d:'escape: reversing'};
if(!s.ok.front) return {l:0,r:0,d:'front sensor fault: safe stop'};
const v=s.vis;
if(s.bump){
  st.dir=v?v.bestDir:(s.left>=s.right?1:-1); st.revUntil=t+280; st.turning=1; st.turnAt=t;
  return {l:-p.speed*.65,r:-p.speed*.65,d:'bumper contact: backing off'};
}
if(v){
  if(st.turning){
    if((Math.abs(v.openAngle)<0.28 && v.centerFree>0.36) || (st.turnAt && t-st.turnAt>2200)){ st.turning=0; }
    else { return {l:-st.dir*p.turnSpeed*0.85, r:st.dir*p.turnSpeed*0.85, d:'YOLO aligning to open gap'}; }
  }
  if(v.centerFree*100 < p.stop+8 || s.front < p.stop || v.moving){
    if(v.openDist < 0.36 && s.ok.rear && s.rear > p.stop){
      st.dir=v.bestDir; st.revUntil=t+320; st.turning=1; st.turnAt=t;
      return {l:-p.speed*.75,r:-p.speed*.75,d:'trapped: backing out'};
    }
    if(Math.abs(v.openAngle)<=0.65 && v.openDist>0.44 && s.front>=p.stop){
      const b=Math.max(-0.65,Math.min(0.65,v.openAngle*1.1));
      return {l:p.speed*(1-b),r:p.speed*(1+b),d:'YOLO path: taking '+(b>0?'left':'right')+' gap'};
    }
    st.dir=v.openAngle>=0?1:-1; st.turning=1; st.turnAt=t;
    return {l:-st.dir*p.turnSpeed*0.85, r:st.dir*p.turnSpeed*0.85, d:'YOLO turning to open gap'};
  }
  if((v.centerFree<1.4||Math.abs(v.openAngle)>0.16)&&v.openDist>v.centerFree+0.15){
    const b=Math.max(-0.55,Math.min(0.55,v.openAngle*0.9));
    return {l:p.speed*(1-b),r:p.speed*(1+b),d:'YOLO path: taking '+(b>0?'left':'right')+' gap'};
  }
  return {l:p.speed,r:p.speed,d:'path clear: forward'};
}
if(st.until>t) return {l:-st.dir*p.turnSpeed, r:st.dir*p.turnSpeed, d:'turning '+(st.dir>0?'left':'right')};
if(s.front<p.stop){
  st.dir=s.left>=s.right?1:-1; st.until=t+p.turnMs;
  return {l:0,r:0,d:'obstacle '+s.front.toFixed(0)+'cm'};
}
return {l:p.speed,r:p.speed,d:'path clear: forward'};`;

let CTL = null, CTLERR = '', cst = { until: 0, revUntil: 0, dir: 1, turning: 0, turnAt: 0 };
function compile(src) {
  try { CTL = new Function('s', 'p', 'st', 't', src); CTLERR = ''; }
  catch (e) { CTLERR = e.message; }
}

function lg(t, m, ty = 'ctl') {
  LOG.push({ t: S ? S.t : 0, m, ty });
  if (LOG.length > 400) LOG.shift();
}

const rnd = sd => () => (sd = (sd * 1664525 + 1013904223) >>> 0) / 4294967296;
const W = (x, z, w, d) => ({ x, z, w, d, vx: 0, vz: 0, st: 1 });
const arena = () => [W(0, -2.025, 4.1, .05), W(0, 2.025, 4.1, .05), W(-2.025, 0, .05, 4), W(2.025, 0, .05, 4)];
const SC = {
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
  OBS = arena().concat((SC[n] || SC.single)());
  S = { x: -1, z: 0, th: 0, vl: 0, vr: 0, pl: 0, pr: 0, t: 0, dist: 0, col: 0, inCol: false, soc: 1, dec: '', steps: 0, vs: 0, turns: 0 };
  cst = { until: 0, revUntil: 0, dir: 1, turning: 0, turnAt: 0 };
  if (typeof window.createDSStore === 'function') DS = window.createDSStore();
  SN.sf.ang = 0; SN.sf.dir = 1;
  SN.sb.ang = 0; SN.sb.dir = 1;
  SCAN.front = 400; SCAN.left = 400; SCAN.right = 400; SCAN.rear = 400; SCAN.leftT = -1; SCAN.rightT = -1; SCAN.frontTh = 0;
  SAMP = []; SER = []; LOG = []; M = { minF: 400, end: null };
  lg(0, `Scenario "${n}" loaded`);
  buildObs();
  sense();
  if (SN.sf.ok) { SCAN.front = SN.sf.cm; SCAN.frontTh = S.th; }
  if (SN.sb.ok) SCAN.rear = SN.sb.cm;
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
  for (const o of OBS) {
    for (const p of obsWalls(o)) {
      const wx = o.x + p.dx, wz = o.z + p.dz;
      const hx = p.w / 2, hz = p.d / 2;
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
    let m = 4;
    for (let i = -2; i <= 2; i++) {
      const an = S.th + q.off + q.ang + i * .105;
      m = Math.min(m, ray(q.ox, q.oz, Math.cos(an), -Math.sin(an)));
    }
    q.hit = m;
    const cm = Math.min(400, Math.max(2, m * 100));
    q.dead = VAL.some(v => v.l === 'err' && (v.c === q.t || v.c === '*')) || FAIL === id;
    q.ok = !q.dead;
    q.cm = q.ok ? Math.round(cm * 3) / 3 : 400;
    q.us = q.ok ? cm * 2 / .0343 : 0;
  }
}

/* ===== PHYSICS: servo sweep, differential drive, acceleration, friction, AABB collision ===== */
function step() {
  // Sweep each SG90 servo continuously between -sweep and +sweep
  const maxRad = Math.max(0, Math.min(90, P.sweep || 0)) * D;
  const dpsRad = Math.max(0, P.servoDps || 0) * D;
  for (const id in SN) {
    const q = SN[id];
    const svOk = !VAL.some(v => v.l === 'err' && (v.c === q.sv || v.c === '*'));
    if (!svOk) continue;
    if (maxRad === 0) { q.ang = 0; continue; }
    q.ang += q.dir * dpsRad * DT;
    if (q.ang >= maxRad) { q.ang = maxRad; q.dir = -1; }
    else if (q.ang <= -maxRad) { q.ang = -maxRad; q.dir = 1; }
  }

  if (S.steps % 4 === 0) {
    sense();
    // Map swept angles to controller inputs; clear stale pre-turn front reading if heading rotated >25°
    const dTh = Math.abs(Math.atan2(Math.sin(S.th - SCAN.frontTh), Math.cos(S.th - SCAN.frontTh)));
    if (!SN.sf.ok) {
      SCAN.front = 400;
    } else {
      if (Math.abs(SN.sf.ang) <= 30 * D || P.sweep < 30) {
        SCAN.front = SN.sf.cm;
        SCAN.frontTh = S.th;
      } else if (dTh > 25 * D) {
        SCAN.front = 400;
        SCAN.frontTh = S.th;
      }
      if (SN.sf.ang >= 45 * D) { SCAN.left = SN.sf.cm; SCAN.leftT = S.t; }
      if (SN.sf.ang <= -45 * D) { SCAN.right = SN.sf.cm; SCAN.rightT = S.t; }
    }
    if (!SN.sb.ok) {
      SCAN.rear = 400;
    } else if (Math.abs(SN.sb.ang) <= 30 * D || P.sweep < 30) {
      SCAN.rear = SN.sb.cm;
    }

    if (typeof syncRobotCam === 'function') syncRobotCam();
    if (typeof window.runYoloDetector === 'function') {
      DET = window.runYoloDetector(robotCam, OBS, S, ray, yoloOn);
    }
    if (typeof window.recordDSSample === 'function' && DS) {
      window.recordDSSample(DS, S, SCAN, DET, SN);
    }

    const s = {
      front: SCAN.front,
      left: SCAN.left,
      right: SCAN.right,
      rear: SCAN.rear,
      x: S.x,
      z: S.z,
      bump: S.inCol,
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
        left: SN.sf.ok && SCAN.leftT >= 0,
        right: SN.sf.ok && SCAN.rightT >= 0
      }
    };

    let c = { l: 0, r: 0, d: 'idle' };
    if (est) c = { l: 0, r: 0, d: 'EMERGENCY STOP' };
    else if (VAL.some(v => v.c === '*')) c = { l: 0, r: 0, d: 'invalid wiring: motors disabled' };
    else if (mode === 'man') {
      const m = { f: [1, 1], b: [-1, -1], l: [-.8, .8], r: [.8, -.8], s: [0, 0] }[man] || [0, 0];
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

  for (const [k, tg] of [['vl', S.pl], ['vr', S.pr]]) {
    const t = tg / 255 * VMAX;
    const a = (Math.abs(t) < 1e-3 ? ACC * 1.6 : ACC) * DT;
    S[k] += Math.max(-a, Math.min(a, t - S[k]));
  }
  const v = (S.vl + S.vr) / 2, w = (S.vr - S.vl) / TRACK;
  S.th += w * DT;
  S.x += v * Math.cos(S.th) * DT;
  S.z -= v * Math.sin(S.th) * DT;
  S.dist += Math.abs(v) * DT;
  S.vs += Math.abs(v) * DT;
  S.v = v; S.w = w;

  for (const o of OBS) if (o.vz) { o.z += o.vz * DT; if (Math.abs(o.z) > 1.4) o.vz *= -1; }

  let hit = false;
  for (const o of OBS) {
    for (const p of obsWalls(o)) {
      const wx = o.x + p.dx, wz = o.z + p.dz;
      const cx = Math.max(wx - p.w / 2, Math.min(S.x, wx + p.w / 2));
      const cz = Math.max(wz - p.d / 2, Math.min(S.z, wz + p.d / 2));
      const dx = S.x - cx, dz = S.z - cz, d = Math.hypot(dx, dz);
      if (d < RR) {
        hit = true;
        const n = d || 1e-6;
        S.x += dx / n * (RR - d);
        S.z += dz / n * (RR - d);
        S.vl = S.vr = 0;
      }
    }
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
    SER.push(`[SIM ${S.t.toFixed(1)}s] F=${SCAN.front.toFixed(0)}(${(SN.sf.ang / D).toFixed(0)}°) L~=${SCAN.left.toFixed(0)} R~=${SCAN.right.toFixed(0)} B=${SCAN.rear.toFixed(0)} PWM=${S.pl | 0}/${S.pr | 0}`);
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

sc.add(new T.HemisphereLight(0xcfe3ff, 0x303840, .85));
const dl = new T.DirectionalLight(0xffffff, .9);
dl.position.set(1.5, 3, 1);
dl.castShadow = true;
dl.shadow.camera.left = dl.shadow.camera.bottom = -3;
dl.shadow.camera.right = dl.shadow.camera.top = 3;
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
  obsM = OBS.map((o, i) => {
    const g = new T.Group();
    const h = i < 4 ? .3 : .2;
    const matObs = new T.MeshStandardMaterial({ color: i < 4 ? 0xb8c0c8 : o.vz ? 0xe0a030 : 0xc0603a, side: T.DoubleSide });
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

// Ultrasonic rays
const rayL = new T.LineSegments(new T.BufferGeometry(), new T.LineBasicMaterial({ color: 0x2fd3a0 }));
rayL.frustumCulled = false;
sc.add(rayL);

// 2 SG90 Servos (Front & Rear) + Rotating HC-SR04 Heads (Turn 2)
for (const id in SN) {
  const q = SN[id];
  const svId = id === 'sf' ? 'servo_f' : 'servo_b';
  // Fixed SG90 servo body mounted on chassis
  bx(.022, .020, .012, 0x2060d0, q.a - (id === 'sf' ? .008 : -.008), .058, -q.b, svId);
  // Rotating head group on top of servo shaft
  const head = new T.Group();
  head.position.set(q.a, .079, -q.b);
  head.rotation.y = q.off;
  robot.add(head);
  q.head = head;
  // White servo horn + bracket
  bx(.006, .004, .020, 0xf2f4f7, 0, -.009, 0, svId, head, .1);
  bx(.006, .010, .006, 0x333333, -.002, -.004, 0, id, head);
  // HC-SR04 board & twin transducer eyes
  bx(.003, .022, .046, 0x1c4fa0, 0, .008, 0, id, head);
  for (const z of [-.0115, .0115]) cy(.008, .012, 0xc8ccd0, .007, .008, z, id, 'x', head);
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

const sp = { sf: [.132, .062, 0], sb: [-.132, .062, 0] };
let n = 0;
for (const id in SN) {
  const q = SN[id], nm = q.t, b = sp[id];
  for (const [pn, col] of [['TRIG', 0xe0d030], ['ECHO', 0x30a0ff]]) {
    n++;
    wire([.05 + n * .005, .0715, n % 2 ? .0125 : -.0125], [b[0], b[1], b[2] + (pn === 'TRIG' ? -.008 : .008)], col, '', () => {
      const r = pin(nm, pn);
      return `${nm} ${pn} ↔ ESP32 GPIO${r[2]} (${r[3] === 'in' ? '5 V echo via divider R1 1k/R2 2k → 3.3 V' : '3.3 V logic output'})`;
    }, .078 + n * .0015);
  }
  wire([.075, .0715, 0], [b[0], b[1] + .004, b[2]], 0xd02020, '', () => `${nm} VCC ← 5 V rail`, .088);
  wire([.08, .0715, 0], [b[0], b[1] - .003, b[2]], 0x111111, '', () => `${nm} GND → common GND`, .052);

  // Servo SIGNAL, 5V, GND wires
  const svNm = q.sv;
  wire([.062 + n * .003, .0715, id === 'sf' ? .0125 : -.0125], [b[0], .058, b[2] + .006], 0xe879f9, '', () => {
    const r = pin(svNm, 'SIGNAL');
    return `${svNm} SIGNAL ↔ ESP32 GPIO${r[2]} (50 Hz PWM)`;
  }, .084 + n * .001);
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

/* ===== CAMERA & POINTER INTERACTION (orbit, part select, tap-to-place obstacle) ===== */
const C = { az: .9, el: .6, r: .9, t: new T.Vector3(), fol: true };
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
  C.r = Math.max(.25, Math.min(5, C.r * (1 + e.deltaY * .001)));
}, { passive: false });

const rc = new T.Raycaster();
const floorPlane = new T.Plane(new T.Vector3(0, 1, 0), 0);

function addObstacleAt(x, z) {
  const wCm = Math.max(5, Math.min(200, +($('#ow')?.value || 30)));
  const dCm = Math.max(5, Math.min(200, +($('#od')?.value || 30)));
  const cx = Math.max(-1.85, Math.min(1.85, x));
  const cz = Math.max(-1.85, Math.min(1.85, z));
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
  sf: ['HC-SR04 Front (on Servo)', 'Ultrasonic ranger 2–400 cm, ~15° cone, 5 V, ECHO is 5 V (needs 1k/2k divider). Sweeps left/right on SG90.', 'HC-SR04 Front', () => sl('sf')],
  sb: ['HC-SR04 Rear (on Servo)', 'Rear ultrasonic ranger 2–400 cm on SG90 servo.', 'HC-SR04 Rear', () => sl('sb')],
  servo_f: ['SG90 Servo Front', `Sweeps Front HC-SR04 ±${P.sweep}° at ${P.servoDps}°/s (PWM 50 Hz).`, 'Servo Front', () => `angle ${(SN.sf.ang / D).toFixed(1)}° (sweep ±${P.sweep}°)`],
  servo_b: ['SG90 Servo Rear', `Sweeps Rear HC-SR04 ±${P.sweep}° at ${P.servoDps}°/s (PWM 50 Hz).`, 'Servo Rear', () => `angle ${(SN.sb.ang / D).toFixed(1)}° (sweep ±${P.sweep}°)`],
  cam: ['OV2640 Camera Module (Sim)', 'Visual-only forward camera mounted on front-right mast, rendered live in ROBOT CAM. Not in Pins table (~14 pins on real OV2640).', '', () => camOn ? 'active (ROBOT CAM live)' : 'hidden'],
  l298n: ['L298N Motor Driver', 'Dual H-bridge, 5–35 V motor supply. Left pair wired in parallel to OUT1/2; right pair to OUT3/4.', 'L298N', () => `A: ${S.pl | 0} (${Math.abs(S.pl) / 2.55 | 0}% ${S.pl > 0 ? 'fwd' : S.pl < 0 ? 'rev' : 'stop'}) · B: ${S.pr | 0} (${Math.abs(S.pr) / 2.55 | 0}% ${S.pr > 0 ? 'fwd' : S.pr < 0 ? 'rev' : 'stop'})`],
  motor: ['DC Geared Motor (TT)', '3–6 V, ~150–250 mA running, stall ~1 A. Each side’s two motors share one driver channel.', '', () => `wheel speeds L ${S.vl.toFixed(2)} / R ${S.vr.toFixed(2)} m/s`],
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
    window.renderDataScience(DS, S, OBS, P, obsWalls);
  }
}
$('#tabs').onclick = e => e.target.dataset.t && tab(e.target.dataset.t);

const pinTable = ps => `<table><tr><th>Component</th><th>Pin</th><th>GPIO</th><th>Type</th></tr>${ps.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td><td>${r[2]}</td><td>${r[3]}</td></tr>`).join('')}</table>`;

function draw() {
  try {
    const e = $('#s_' + cur);
    if (!e) return;
    if (cur === 'Dash') {
      const sideNote = P.sweep < 45 ? ' <span class=warn>(sweep &lt;45° stale)</span>' : '';
      e.innerHTML = `<table>${[
        ['Front (center)', `${SCAN.front.toFixed(1)} cm · ${sl('sf')}`],
        ['Left (swept)', `${SCAN.left.toFixed(1)} cm${sideNote}`],
        ['Right (swept)', `${SCAN.right.toFixed(1)} cm${sideNote}`],
        ['Rear (center)', `${SCAN.rear.toFixed(1)} cm · ${sl('sb')}`],
        ['Servo F / R', `${(SN.sf.ang / D).toFixed(0)}° / ${(SN.sb.ang / D).toFixed(0)}°`],
        ['PWM L / R', `${S.pl | 0} / ${S.pr | 0}`],
        ['Speed', `${(S.v || 0).toFixed(2)} m/s`],
        ['Battery (model)', `${(6 + 2.4 * S.soc).toFixed(2)} V`],
        ['Position', `${S.x.toFixed(2)}, ${S.z.toFixed(2)} m`],
        ['Heading', `${((S.th / D % 360 + 360) % 360).toFixed(0)}°`],
        ['Mode', mode + (est ? ' (E-STOP)' : '')],
        ['Collisions', `${S.col}${S.inCol ? ' <span class=err>● contact</span>' : ''}`],
        ['Buzzer', buzzState === 'off' ? (buzzMuted ? 'muted (off)' : 'off') : `<span class=${buzzState.includes('ALARM') ? 'err' : 'warn'}>${buzzMuted ? '🔇 ' : '🔊 '}${buzzState}${buzzMuted ? ' [muted]' : ''} (${buzzMinCm.toFixed(0)} cm)</span>`],
        ['YOLO Vision', yoloOn ? `${DET.boxes.length} obj · L:${DET.leftFree.toFixed(1)} C:${DET.centerFree.toFixed(1)} R:${DET.rightFree.toFixed(1)}m (${DET.inferMs.toFixed(1)}ms)` : '<span class=k>disabled</span>'],
        ['Decision', S.dec],
        ['Sim time', S.t.toFixed(1) + ' s']
      ].map(a => `<tr><td class=k>${a[0]}</td><td>${a[1]}</td></tr>`).join('')}</table>
      <div class=row><label>Sensor fault: <select id=fs><option value="">none</option><option value=sf>front</option><option value=sb>rear</option></select></label></div>`;
      const f = $('#fs');
      if (f) {
        f.value = FAIL;
        f.onchange = () => { FAIL = f.value; lg(S.t, 'Sensor fault injected: ' + (FAIL || 'none'), 'val'); };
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
  const hdr = 't,front_cm,vis_center_cm,min_obs_cm,speed_cms,yolo_det,yolo_conf,col\n';
  $('#dsOut').textContent = hdr + DS.hist.slice(-15).map(h =>
    [h.t.toFixed(2), h.front.toFixed(1), h.vis.toFixed(1), h.minObs.toFixed(1), h.spd.toFixed(1), h.det, h.conf.toFixed(2), h.col].join(',')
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
$('#rst').onclick = () => { est = false; $('#es').textContent = 'E-STOP'; load(mode === 'test' ? $('#scs').value : 'multiple'); running = true; $('#run').textContent = '⏸ Pause'; };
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

/* Camera view presets & toggles */
document.querySelectorAll('[data-v]').forEach(b => b.onclick = () => {
  const v = views[b.dataset.v];
  C.az = v[0]; C.el = v[1]; C.r = b.dataset.v === 'p' ? .9 : .8;
});

/* Manual D-Pad: Hold-to-move (Turn 5) */
function stopManual() {
  man = 's';
  document.querySelectorAll('#dp button.held').forEach(b => b.classList.remove('held'));
}
document.querySelectorAll('#dp button[data-d]').forEach(b => {
  const dir = b.dataset.d;
  b.addEventListener('pointerdown', e => {
    e.preventDefault();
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
  if (!heldKeys.size) { stopManual(); return; }
  const lastCode = Array.from(heldKeys).pop();
  const dir = KM[lastCode];
  if (!dir) { stopManual(); return; }
  if (mode !== 'man') setMode('man');
  man = dir;
  document.querySelectorAll('#dp button.held').forEach(b => b.classList.remove('held'));
  const btn = document.querySelector(`#dp button[data-d="${dir}"]`);
  if (btn) btn.classList.add('held');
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
  let changed = false;
  if (heldKeys.delete(e.code)) changed = true;
  if (heldKeys.delete(e.key)) changed = true;
  if (changed) syncKeyboardMove();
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
let last = performance.now(), acc = 0, ui = 0;
load('multiple');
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
    buzzMinCm = Math.min(SN.sf.ok ? SN.sf.cm : 400, SN.sb.ok ? SN.sb.cm : 400, SCAN.front, SCAN.rear);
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

    OBS.forEach((o, i) => obsM[i] && obsM[i].position.set(o.x, i < 4 ? .15 : .1, o.z));

    const pts = [];
    if (rayL.visible) {
      for (const id in SN) {
        const q = SN[id];
        for (let i = -2; i <= 2; i++) {
          const an = S.th + q.off + q.ang + i * .105;
          const d = Math.min(q.hit, 2);
          pts.push(q.ox, .085, q.oz, q.ox + Math.cos(an) * d, .085, q.oz - Math.sin(an) * d);
        }
      }
    }
    rayL.geometry.setAttribute('position', new T.Float32BufferAttribute(pts, 3));

    setCam();
    const w = $('#view').clientWidth, h = $('#view').clientHeight;
    if (w > 0 && h > 0) {
      R.setScissorTest(false);
      R.setViewport(0, 0, w, h);
      R.render(sc, cam);

      // Render live ROBOT CAM PIP inside #camView (Turn 7 + YOLO overlay)
      if (camOn) {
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

          if (typeof window.runYoloDetector === 'function') {
            DET = window.runYoloDetector(robotCam, OBS, S, ray, yoloOn);
          }
          if (typeof window.drawYoloOverlay === 'function') {
            window.drawYoloOverlay(DET, yoloOn, camOn);
          }
        }
      }
    }

    if (now - ui > 200) {
      ui = now;
      if (cur === 'Dash') draw();
      else if (cur === 'Data' && typeof window.renderDataScience === 'function' && DS) {
        window.renderDataScience(DS, S, OBS, P, obsWalls);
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
