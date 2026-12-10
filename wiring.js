/* ===== 3D INTERACTIVE CAR WIRING WORKBENCH (Three.js, live from PINS, HW, VAL) ===== */
(function () {
  const T = THREE;
  let inited = false, active = false, showLabels = true;
  let wCv, wR, wSc, wCam, wRoot, wWiresGrp, wHiGrp, wLabelsEl, wInfoEl, wValEl;
  let clickMeshes = [], wireEntries = [], partDetails = {}, compLabels = [], selWire = null;

  // Orbit + pan camera state (framed so ALL components & pins fit cleanly)
  const WC = { az: 0.0, el: 0.96, r: 15.8, tx: 0.15, tz: 0.55 };
  const W_VIEWS = {
    iso:   { az: 0.0,  el: 0.96, r: 15.8, tx: 0.15, tz: 0.55 },
    top:   { az: 0.0,  el: 1.54, r: 15.8, tx: 0.15, tz: 0.55 },
    front: { az: 0.0,  el: 0.48, r: 15.0, tx: 0.15, tz: 0.55 }
  };

  function setWCam() {
    if (!wCam) return;
    wCam.position.set(
      WC.tx + WC.r * Math.cos(WC.el) * Math.sin(WC.az),
      WC.r * Math.sin(WC.el),
      WC.tz + WC.r * Math.cos(WC.el) * Math.cos(WC.az)
    );
    wCam.lookAt(WC.tx, 0.15, WC.tz);
  }

  function resizeWiring() {
    if (!inited || !wCv) return;
    const wrap = wCv.parentElement;
    if (!wrap) return;
    const w = wrap.clientWidth, h = wrap.clientHeight;
    if (w <= 0 || h <= 0) return;
    wR.setSize(w, h, false);
    wCam.aspect = w / h;
    wCam.updateProjectionMatrix();
  }
  window.resizeWiring = resizeWiring;

  function makeCanvasTex(w, h, drawFn) {
    const c = document.createElement('canvas');
    c.width = w; c.height = h;
    drawFn(c.getContext('2d'), w, h);
    const tex = new T.CanvasTexture(c);
    tex.anisotropy = 4;
    return tex;
  }

  function mat(col, extra = {}) {
    return new T.MeshStandardMaterial({ color: col, roughness: .48, metalness: .25, ...extra });
  }

  function bx(w, h, d, col, x, y, z, par, tag, extra = {}) {
    const m = new T.Mesh(new T.BoxGeometry(w, h, d), mat(col, extra));
    m.position.set(x, y, z);
    m.castShadow = true;
    m.receiveShadow = true;
    if (tag) { m.userData.wPart = tag; clickMeshes.push(m); }
    par.add(m);
    return m;
  }

  function cy(r, l, col, x, y, z, ax, par, tag, extra = {}) {
    const m = new T.Mesh(new T.CylinderGeometry(r, r, l, 22), mat(col, extra));
    if (ax === 'x') m.rotation.z = Math.PI / 2;
    if (ax === 'z') m.rotation.x = Math.PI / 2;
    m.position.set(x, y, z);
    m.castShadow = true;
    m.receiveShadow = true;
    if (tag) { m.userData.wPart = tag; clickMeshes.push(m); }
    par.add(m);
    return m;
  }

  // Flat silkscreen decal strip on PCB surface
  function silkStrip(labels, x, y, z, w, d, horizontal, par, bg = '#152238', fg = '#e2e8f0') {
    const tex = makeCanvasTex(horizontal ? 512 : 128, horizontal ? 128 : 1024, (g, cw, ch) => {
      g.fillStyle = bg; g.fillRect(0, 0, cw, ch);
      g.fillStyle = fg;
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      const n = labels.length;
      if (horizontal) {
        g.font = `bold ${n > 4 ? 22 : 28}px monospace`;
        labels.forEach((lbl, i) => g.fillText(lbl, ((i + .5) / n) * cw, ch / 2));
      } else {
        g.font = `bold ${n > 8 ? 26 : 32}px monospace`;
        labels.forEach((lbl, i) => g.fillText(lbl, cw / 2, ((i + .5) / n) * ch));
      }
    });
    const m = new T.Mesh(new T.PlaneGeometry(w, d), new T.MeshBasicMaterial({ map: tex }));
    m.rotation.x = -Math.PI / 2;
    m.position.set(x, y, z);
    par.add(m);
  }

  function pinRow(count, startX, y, startZ, dx, dz, par, tag) {
    const pts = [];
    for (let i = 0; i < count; i++) {
      const px = startX + i * dx, pz = startZ + i * dz;
      bx(.095, .06, .095, 0x15191f, px, y, pz, par, tag);
      bx(.038, .15, .038, 0xfbbf24, px, y + .055, pz, par, tag, { metalness: .85, roughness: .25 });
      pts.push([px, y + .13, pz]);
    }
    return pts;
  }

  function screwTerm(count, x, y, z, dz, par, tag) {
    const w = .28, d = count * Math.abs(dz) + .12;
    bx(w, .24, d, 0x1d4ed8, x, y, z, par, tag, { roughness: .4 });
    const pts = [];
    const z0 = z - ((count - 1) * dz) / 2;
    for (let i = 0; i < count; i++) {
      const pz = z0 + i * dz;
      cy(.065, .04, 0xcbd5e1, x, y + .125, pz, 'y', par, tag, { metalness: .88, roughness: .22 });
      bx(.08, .02, .018, 0x334155, x, y + .148, pz, par, tag);
      pts.push([x + (x > 3.4 ? .14 : -.14), y + .03, pz]);
    }
    return pts;
  }

  function resistor3D(x, y, z, rotY, bands, par, tag) {
    const g = new T.Group();
    g.position.set(x, y, z);
    g.rotation.y = rotY;
    cy(.015, .64, 0xcbd5e1, 0, 0, 0, 'z', g, tag, { metalness: .85 });
    cy(.054, .26, 0xd8b98a, 0, 0, 0, 'z', g, tag, { roughness: .55, metalness: .05 });
    [-.08, -.03, .02, .08].forEach((bxPos, idx) => {
      cy(.057, .026, bands[idx], bxPos, 0, 0, 'z', g, tag, { roughness: .4, metalness: .1 });
    });
    par.add(g);
  }

  function addLabel(text, x, y, z, isErr = false) {
    if (!wLabelsEl) return;
    const div = document.createElement('div');
    div.className = 'w-lbl' + (isErr ? ' err' : '');
    div.textContent = text;
    wLabelsEl.appendChild(div);
    compLabels.push({ el: div, pos: new T.Vector3(x, y, z) });
  }

  // Exact polyline with rounded corners (never overshoots pin tips!)
  function buildRoundedPath(rawPts, r = 0.12) {
    // Deduplicate consecutive identical points
    const pts = [];
    for (const arr of rawPts) {
      const v = new T.Vector3(arr[0], arr[1], arr[2]);
      if (!pts.length || pts[pts.length - 1].distanceTo(v) > 1e-4) pts.push(v);
    }
    if (pts.length < 2) return null;
    const path = new T.CurvePath();
    if (pts.length === 2) {
      path.add(new T.LineCurve3(pts[0], pts[1]));
      return path;
    }
    let cur = pts[0];
    for (let i = 1; i < pts.length - 1; i++) {
      const prev = pts[i - 1], corner = pts[i], next = pts[i + 1];
      const v1 = new T.Vector3().subVectors(corner, prev);
      const v2 = new T.Vector3().subVectors(next, corner);
      const l1 = v1.length(), l2 = v2.length();
      const cr = Math.min(r, l1 * 0.42, l2 * 0.42);
      if (cr < 1e-3) {
        path.add(new T.LineCurve3(cur, corner));
        cur = corner;
        continue;
      }
      const pIn  = corner.clone().sub(v1.normalize().multiplyScalar(cr));
      const pOut = corner.clone().add(v2.normalize().multiplyScalar(cr));
      if (cur.distanceTo(pIn) > 1e-4) path.add(new T.LineCurve3(cur, pIn));
      path.add(new T.QuadraticBezierCurve3(pIn, corner, pOut));
      cur = pOut;
    }
    if (cur.distanceTo(pts[pts.length - 1]) > 1e-4) path.add(new T.LineCurve3(cur, pts[pts.length - 1]));
    return path;
  }

  function showInfoHTML(html) {
    if (wInfoEl) wInfoEl.innerHTML = html;
  }

  function init3DWiring() {
    if (inited) return;
    wCv = document.getElementById('wCanvas');
    wLabelsEl = document.getElementById('wLabels');
    wInfoEl = document.getElementById('wireInfo');
    wValEl = document.getElementById('wireVal');
    if (!wCv) return;

    wR = new T.WebGLRenderer({ canvas: wCv, antialias: true });
    wR.shadowMap.enabled = true;
    wSc = new T.Scene();
    wSc.background = new T.Color(0x0b1016);

    wCam = new T.PerspectiveCamera(42, 1, .1, 60);
    setWCam();

    wSc.add(new T.HemisphereLight(0xdbeafe, 0x1e293b, .92));
    const key = new T.DirectionalLight(0xffffff, .95);
    key.position.set(4, 11, 5);
    key.castShadow = true;
    key.shadow.camera.left = key.shadow.camera.bottom = -10;
    key.shadow.camera.right = key.shadow.camera.top = 10;
    key.shadow.mapSize.set(2048, 2048);
    wSc.add(key);
    const fill = new T.DirectionalLight(0x93c5fd, .35);
    fill.position.set(-6, 5, -4);
    wSc.add(fill);

    const matMesh = new T.Mesh(new T.PlaneGeometry(18, 12.5), mat(0x111923, { roughness: .85, metalness: .05 }));
    matMesh.rotation.x = -Math.PI / 2;
    matMesh.position.set(0.75, 0, 0.35);
    matMesh.receiveShadow = true;
    wSc.add(matMesh);

    const wGrid = new T.GridHelper(18, 36, 0x1f3a4d, 0x1a2634);
    wGrid.position.set(0.75, .003, 0.35);
    wSc.add(wGrid);

    wRoot = new T.Group();
    wWiresGrp = new T.Group();
    wHiGrp = new T.Group();
    wSc.add(wRoot);
    wSc.add(wWiresGrp);
    wSc.add(wHiGrp);

    // Orbit / Pan / Zoom interactions
    let drag = null, moved = 0, panMode = false;
    wCv.addEventListener('contextmenu', e => e.preventDefault());
    wCv.addEventListener('pointerdown', e => {
      drag = [e.clientX, e.clientY];
      moved = 0;
      panMode = e.button === 2 || e.shiftKey;
      wCv.setPointerCapture(e.pointerId);
    });
    wCv.addEventListener('pointermove', e => {
      if (!drag) return;
      const dx = e.clientX - drag[0], dy = e.clientY - drag[1];
      moved += Math.abs(dx) + Math.abs(dy);
      if (panMode) {
        const s = WC.r * 0.0014;
        const cosA = Math.cos(WC.az), sinA = Math.sin(WC.az);
        WC.tx -= (dx * cosA - dy * sinA) * s;
        WC.tz -= (dx * sinA + dy * cosA) * s;
      } else {
        WC.az -= dx * .007;
        WC.el = Math.max(.22, Math.min(1.55, WC.el + dy * .007));
      }
      drag = [e.clientX, e.clientY];
      setWCam();
    });
    wCv.addEventListener('wheel', e => {
      e.preventDefault();
      WC.r = Math.max(3.5, Math.min(22, WC.r * (1 + e.deltaY * .001)));
      setWCam();
    }, { passive: false });

    const rc = new T.Raycaster();
    wCv.addEventListener('pointerup', e => {
      drag = null;
      if (moved > 6) return;
      const b = wCv.getBoundingClientRect();
      rc.setFromCamera(new T.Vector2((e.clientX - b.left) / b.width * 2 - 1, -(e.clientY - b.top) / b.height * 2 + 1), wCam);
      const hits = rc.intersectObjects(clickMeshes);
      if (!hits.length) return;
      const u = hits[0].object.userData;
      if (selWire) {
        selWire.material.emissive.setHex(0x000000);
        selWire = null;
      }
      wHiGrp.clear();

      if (u.wireIdx != null) {
        selWire = hits[0].object;
        selWire.material.emissive.setHex(0x666666);
        const wObj = wireEntries[u.wireIdx];
        if (wObj) {
          // Highlight both connected pin endpoints in 3D
          [wObj.p1, wObj.p2].forEach(pt => {
            if (!pt) return;
            const orb = new T.Mesh(new T.SphereGeometry(.075, 14, 14), new T.MeshBasicMaterial({ color: 0xffffff }));
            orb.position.set(pt[0], pt[1] + .02, pt[2]);
            wHiGrp.add(orb);
          });
          showInfoHTML(`<strong>🔌 Wire:</strong> <span style="color:var(--ac)">${wObj.from}</span> <b>↔</b> <span style="color:var(--ac)">${wObj.to}</span> <span class="k">| ${wObj.signal}</span>`);
        }
      } else if (u.wPart) {
        const pd = partDetails[u.wPart];
        if (pd) {
          showInfoHTML(`<strong>🧩 ${pd.title}:</strong> ${pd.pins.map(([pn, conn]) => `<code>${pn}</code> → ${conn}`).join(' &nbsp;·&nbsp; ')}`);
        } else {
          showInfoHTML(`<strong>🧩 ${u.wPart}</strong>`);
        }
      }
    });

    document.querySelectorAll('[data-wv]').forEach(btn => {
      btn.onclick = () => {
        document.querySelectorAll('[data-wv]').forEach(x => x.classList.remove('on'));
        btn.classList.add('on');
        Object.assign(WC, W_VIEWS[btn.dataset.wv]);
        setWCam();
      };
    });
    const lblBtn = document.getElementById('wLblBtn');
    if (lblBtn) {
      lblBtn.onclick = () => {
        showLabels = !showLabels;
        lblBtn.classList.toggle('on', showLabels);
        if (wLabelsEl) wLabelsEl.style.display = showLabels ? 'block' : 'none';
      };
    }

    inited = true;
    resizeWiring();
    requestAnimationFrame(wLoop);
  }

  function wLoop() {
    if (active && inited) {
      wR.render(wSc, wCam);
      if (showLabels && wLabelsEl) {
        const w = wCv.clientWidth, h = wCv.clientHeight;
        for (const l of compLabels) {
          const p = l.pos.clone().project(wCam);
          if (p.z > 1) { l.el.style.display = 'none'; continue; }
          l.el.style.display = '';
          l.el.style.left = ((p.x * .5 + .5) * w) + 'px';
          l.el.style.top  = ((-p.y * .5 + .5) * h) + 'px';
        }
      }
    }
    requestAnimationFrame(wLoop);
  }

  window.setWiringActive = function (isOn) {
    active = isOn;
    if (isOn) {
      init3DWiring();
      resizeWiring();
    }
  };

  window.renderWiring = function renderWiring(PINS, HW, VAL, pinFn) {
    init3DWiring();
    if (!inited) return;

    if (wValEl) wValEl.innerHTML = '';

    const hasErr = (comp) => VAL.some(v => v.l === 'err' && (v.c === comp || v.c === '*' || (comp && v.c && v.c.startsWith(comp))));

    wRoot.clear();
    wWiresGrp.clear();
    wHiGrp.clear();
    if (wLabelsEl) wLabelsEl.innerHTML = '';
    clickMeshes = [];
    wireEntries = [];
    partDetails = {};
    compLabels = [];
    selWire = null;

    function faultHalo(x, z, w, d, comp) {
      if (!comp || !hasErr(comp)) return false;
      bx(w, .012, d, 0x7f1d1d, x, .01, z, wRoot, comp, { emissive: 0xdc2626, emissiveIntensity: .6 });
      return true;
    }

    const C = {
      v5: 0xe53935, v3: 0xfb8c00, gnd: 0x475569, dig: 0x34d399,
      echo: 0x38bdf8, pwm: 0xc084fc, i2c: 0x2dd4bf, motA: 0xf59e0b, motB: 0xec4899, err: 0xff3b3b
    };

    function boot(pt, col = 0x111827) {
      bx(.085, .11, .085, col, pt[0], pt[1] - .02, pt[2], wWiresGrp);
    }

    function junctionDot(pt, col) {
      const m = new T.Mesh(new T.SphereGeometry(.045, 10, 10), mat(col, { roughness: .35 }));
      m.position.set(pt[0], pt[1], pt[2]);
      wWiresGrp.add(m);
    }

    // Orthogonal pin-to-pin wire with Dupont boots & exact pin entry
    function trace(pts, col, fromLbl, toLbl, signal, radius = .024, boots = true) {
      if (boots) {
        boot(pts[0]);
        boot(pts[pts.length - 1]);
      }
      const path = buildRoundedPath(pts, .11);
      if (!path) return;
      const geo = new T.TubeGeometry(path, Math.max(24, pts.length * 10), radius, 7, false);
      const m = new T.Mesh(geo, new T.MeshStandardMaterial({ color: col, roughness: .40, metalness: .15 }));
      m.castShadow = true;
      m.userData.wireIdx = wireEntries.length;
      wireEntries.push({
        from: fromLbl,
        to: toLbl,
        signal,
        p1: pts[0],
        p2: pts[pts.length - 1],
        desc: `${fromLbl} ↔ ${toLbl} (${signal})`
      });
      wWiresGrp.add(m);
      clickMeshes.push(m);
    }

    // Helper for clean 2-point orthogonal lift+lane routing
    function routePin(p1, p2, laneX, lift, col, fromLbl, toLbl, signal) {
      const pts = [
        p1,
        [p1[0], lift, p1[2]],
        [laneX, lift, p1[2]],
        [laneX, lift, p2[2]],
        [p2[0], lift, p2[2]],
        p2
      ];
      trace(pts, col, fromLbl, toLbl, signal);
    }

    // ===== 1. ESP32 DEVKIT V1 (CENTER) =====
    const espTag = 'ESP32';
    bx(1.85, .10, 3.45, 0x161b22, 0, .06, 0, wRoot, espTag, { roughness: .55 });
    bx(1.10, .03, .45, 0x1f2937, 0, .12, -1.42, wRoot, espTag);
    bx(.85, .02, .05, 0xeab308, 0, .14, -1.55, wRoot, espTag, { metalness: .85 });
    bx(.05, .02, .25, 0xeab308, -.40, .14, -1.45, wRoot, espTag, { metalness: .85 });
    bx(.05, .02, .25, 0xeab308, .40, .14, -1.45, wRoot, espTag, { metalness: .85 });

    const wroomTex = makeCanvasTex(256, 256, (g, w, h) => {
      g.fillStyle = '#bfc7d1'; g.fillRect(0, 0, w, h);
      g.strokeStyle = '#64748b'; g.lineWidth = 6; g.strokeRect(8, 8, w - 16, h - 16);
      g.fillStyle = '#1e293b'; g.font = 'bold 24px system-ui'; g.textAlign = 'center';
      g.fillText('ESP-WROOM-32', w / 2, 110);
      g.font = '18px monospace'; g.fillText('Wi-Fi + BLE', w / 2, 150);
    });
    const rfMesh = new T.Mesh(new T.BoxGeometry(.96, .16, 1.08), mat(0xffffff, { map: wroomTex, metalness: .65, roughness: .3 }));
    rfMesh.position.set(0, .18, -.62); rfMesh.castShadow = true; rfMesh.userData.wPart = espTag; clickMeshes.push(rfMesh); wRoot.add(rfMesh);
    bx(.26, .06, .26, 0x0f172a, .10, .14, .45, wRoot, espTag);
    bx(.22, .07, .18, 0x111827, -.16, .14, .88, wRoot, espTag);
    bx(.08, .04, .08, 0xef4444, .28, .13, .98, wRoot, espTag, { emissive: 0xdc2626, emissiveIntensity: .8 });
    bx(.48, .16, .34, 0xcbd5e1, 0, .16, 1.62, wRoot, espTag, { metalness: .85 });
    bx(.18, .08, .18, 0x94a3b8, -.40, .15, 1.50, wRoot, espTag);
    bx(.18, .08, .18, 0x94a3b8, .40, .15, 1.50, wRoot, espTag);

    const LEFT_PINS  = ['3V3', 'EN', 36, 39, 34, 35, 32, 33, 25, 26, 27, 14, 12, 'GND_L', 13, 0];
    const RIGHT_PINS = ['VIN', 'GND_R', 15, 2, 4, 16, 17, 5, 18, 19, 21, 'RX0', 'TX0', 22, 23, 'GND2'];
    const lPts = pinRow(16, -.80, .13, -1.31, 0, .175, wRoot, espTag);
    const rPts = pinRow(16,  .80, .13, -1.31, 0, .175, wRoot, espTag);
    silkStrip(LEFT_PINS.map(p => p === 'GND_L' ? 'GND' : (typeof p === 'number' ? 'G' + p : p)), -.60, .114, 0.0, .26, 2.84, false, wRoot, '#111827', '#93c5fd');
    silkStrip(RIGHT_PINS.map(p => (p === 'GND_R' || p === 'GND2') ? 'GND' : (typeof p === 'number' ? 'G' + p : p)), .60, .114, 0.0, .26, 2.84, false, wRoot, '#111827', '#93c5fd');

    const espPos = {};
    LEFT_PINS.forEach((p, i) => { espPos[String(p)] = lPts[i]; });
    RIGHT_PINS.forEach((p, i) => { espPos[String(p)] = rPts[i]; });
    espPos['3'] = espPos['RX0'];
    espPos['1'] = espPos['TX0'];
    const gPos = (g, side) => espPos[String(g)] || [side === 'L' ? -1.05 : 1.05, .24, -1.45];
    const gSide = (g) => LEFT_PINS.includes(g) ? 'L' : 'R';
    addLabel('ESP32 DevKit (32-Pin)', 0, .35, -1.92);

    partDetails[espTag] = {
      title: 'ESP32 DevKit V1 (30-Pin)',
      pins: PINS.map(r => [`GPIO${r[2]}`, `${r[0]} ${r[1]} (${r[3]})`])
    };

    // ===== 2. CAMERA MODULE (OV2640 SIM) — ADDED TO WIRING PAGE =====
    const camX = -1.75, camZ = -3.85;
    const camTag = 'OV2640 Camera';
    bx(1.35, .09, 1.00, 0x0f172a, camX, .06, camZ, wRoot, camTag);
    // Silver camera sensor barrel + dark lens + flex ribbon
    bx(.48, .12, .48, 0x1e293b, camX - .18, .16, camZ, wRoot, camTag);
    cy(.18, .20, 0x94a3b8, camX - .18, .28, camZ, 'y', wRoot, camTag, { metalness: .85, roughness: .25 });
    cy(.11, .21, 0x020617, camX - .18, .29, camZ, 'y', wRoot, camTag, { roughness: .1 });
    bx(.32, .03, .22, 0xb45309, camX + .16, .12, camZ, wRoot, camTag); // flex ribbon
    const camPts = pinRow(3, camX + .54, .12, camZ - .18, 0, .18, wRoot, camTag);
    silkStrip(['3V3', 'GND', 'CAM'], camX + .36, .11, camZ, .24, .56, false, wRoot, '#0f172a', '#38bdf8');
    addLabel('Robot Cam (OV2640 Sim)', camX, .48, camZ - .65);
    partDetails[camTag] = {
      title: 'OV2640 Camera Module (ROBOT CAM Sim)',
      pins: [
        ['3V3', 'ESP32 3.3V Power'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'],
        ['DATA', 'Simulated live feed (OV2640 uses ~14 pins in real hardware, virtualized here)']
      ]
    };

    // ===== 2B. HC-05 BLUETOOTH MODULE =====
    const btModX = 0.70, btModZ = -3.85;
    const btModTag = 'HC-05 Bluetooth';
    const btModErr = faultHalo(btModX, btModZ, 1.55, 1.0, btModTag);
    bx(1.30, .08, .72, 0x1d4ed8, btModX, .06, btModZ, wRoot, btModTag);
    // Clear heatshrink highlight + gold Bluetooth meander antenna + SMD IC + status LED
    bx(.30, .025, .58, 0xeab308, btModX - .46, .11, btModZ, wRoot, btModTag, { metalness: .85 });
    bx(.38, .06, .38, 0x0f172a, btModX - .05, .13, btModZ, wRoot, btModTag);
    bx(.07, .04, .07, 0xef4444, btModX + .25, .12, btModZ + .20, wRoot, btModTag, { emissive: 0xdc2626, emissiveIntensity: .8 });
    const hcPts = pinRow(4, btModX + .54, .12, btModZ - .27, 0, .18, wRoot, btModTag);
    silkStrip(['VCC', 'GND', 'TXD', 'RXD'], btModX + .36, .11, btModZ, .24, .70, false, wRoot, '#1e3a8a', '#f8fafc');
    addLabel('HC-05 Bluetooth', btModX, .40, btModZ - .52, btModErr);
    const hcTx = pinFn('HC-05 Bluetooth', 'TXD'), hcRx = pinFn('HC-05 Bluetooth', 'RXD');
    partDetails[btModTag] = {
      title: 'HC-05 / HC-06 Bluetooth Module',
      pins: [
        ['VCC', '5V Regulated Rail'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'],
        ['TXD', hcTx ? `ESP32 GPIO${hcTx[2]} (RX)` : 'Unmapped'],
        ['RXD', hcRx ? `ESP32 GPIO${hcRx[2]} (TX)` : 'Unmapped']
      ]
    };

    // ===== 2C. FULL-SIZE BREADBOARD (830-TIE) =====
    const bbX = 0.0, bbZ = 3.40;
    const bbTag = 'Full Breadboard';
    bx(3.45, .18, 1.85, 0xf1f5f9, bbX, .09, bbZ, wRoot, bbTag, { roughness: .55 });
    bx(3.45, .04, .14, 0xcbd5e1, bbX, .17, bbZ, wRoot, bbTag); // center IC groove
    const bbTex = makeCanvasTex(1024, 512, (g, w, h) => {
      g.fillStyle = '#f8fafc'; g.fillRect(0, 0, w, h);
      // Red (+) and Blue (-) power rail stripes at top and bottom
      g.fillStyle = '#dc2626'; g.fillRect(24, 18, w - 48, 8); g.fillRect(24, h - 86, w - 48, 8);
      g.fillStyle = '#2563eb'; g.fillRect(24, 78, w - 48, 8); g.fillRect(24, h - 26, w - 48, 8);
      // Power rail tie holes
      g.fillStyle = '#1e293b';
      for (let c = 0; c < 50; c++) {
        const px = 34 + c * 19 + Math.floor(c / 5) * 4;
        if (px > w - 34) break;
        g.fillRect(px, 34, 7, 7); g.fillRect(px, 56, 7, 7);
        g.fillRect(px, h - 68, 7, 7); g.fillRect(px, h - 46, 7, 7);
      }
      // Center IC groove
      g.fillStyle = '#cbd5e1'; g.fillRect(0, h / 2 - 14, w, 28);
      // 63 columns x 2 banks of 5 tie holes
      g.fillStyle = '#1e293b';
      for (let c = 0; c < 63; c++) {
        const px = 28 + c * 15.4;
        for (let r = 0; r < 5; r++) {
          g.fillRect(px, 108 + r * 24, 7, 7);
          g.fillRect(px, h / 2 + 28 + r * 24, 7, 7);
        }
      }
    });
    const bbTop = new T.Mesh(new T.PlaneGeometry(3.36, 1.76), new T.MeshBasicMaterial({ map: bbTex }));
    bbTop.rotation.x = -Math.PI / 2; bbTop.position.set(bbX, .185, bbZ); bbTop.userData.wPart = bbTag; clickMeshes.push(bbTop); wRoot.add(bbTop);
    addLabel('Full Breadboard (830-tie)', bbX, .36, bbZ - 1.05);
    partDetails[bbTag] = {
      title: 'Full-Size Breadboard (830 tie-points + Power Rails)',
      pins: [['+ / − Rails', '5V / 3.3V & GND distribution rails'], ['Main Matrix', '63 columns for ESP32, divider resistors & jumpers']]
    };

    // ===== 2E. LINE TRACK SENSOR (3-CH TCRT5000 IR) =====
    const ltX = 0.0, ltZ = 4.88;
    const ltTag = 'Line Track Sensor';
    bx(1.85, .08, .72, 0x0f172a, ltX, .06, ltZ, wRoot, ltTag);
    [-0.55, 0.0, 0.55].forEach(dx => {
      bx(.22, .11, .16, 0x111827, ltX + dx, .14, ltZ + .18, wRoot, ltTag);
      cy(.035, .04, 0x3b82f6, ltX + dx - .05, .20, ltZ + .18, 'y', wRoot, ltTag);
      cy(.035, .04, 0x020617, ltX + dx + .05, .20, ltZ + .18, 'y', wRoot, ltTag);
    });
    bx(.22, .12, .22, 0x1d4ed8, ltX - .72, .14, ltZ - .10, wRoot, ltTag); // trim pot
    const ltPts = pinRow(5, ltX - .36, .12, ltZ - .28, .18, 0, wRoot, ltTag);
    silkStrip(['VCC', 'GND', 'L', 'C', 'R'], ltX, .105, ltZ - .10, .92, .16, true, wRoot, '#0f172a', '#2fd3a0');
    addLabel('Line Track Sensor (L/C/R)', ltX, .38, ltZ - .42);
    const ltL = pinFn('Line Track', 'L'), ltC = pinFn('Line Track', 'C'), ltR = pinFn('Line Track', 'R');
    partDetails[ltTag] = {
      title: 'IR Line Tracking Sensor (3-Channel TCRT5000)',
      pins: [
        ['VCC', '5V Rail'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'],
        ['L (Left)', ltL ? `ESP32 GPIO${ltL[2]}` : 'Unmapped'],
        ['C (Center)', ltC ? `ESP32 GPIO${ltC[2]}` : 'Unmapped'],
        ['R (Right)', ltR ? `ESP32 GPIO${ltR[2]}` : 'Unmapped']
      ]
    };

    // ===== 2F. LIGHT SENSOR (LDR PHOTORESISTOR) =====
    const ldrX = -2.35, ldrZ = 4.60;
    const ldrTag = 'Light Sensor (LDR)';
    bx(1.15, .08, .70, 0x1d4ed8, ldrX, .06, ldrZ, wRoot, ldrTag);
    cy(.16, .06, 0xc2410c, ldrX - .26, .13, ldrZ, 'y', wRoot, ldrTag); // CdS photoresistor cell
    bx(.22, .05, .04, 0xfdba74, ldrX - .26, .165, ldrZ, wRoot, ldrTag);
    bx(.22, .12, .22, 0x2563eb, ldrX + .06, .14, ldrZ, wRoot, ldrTag); // trim pot
    const ldrPts = pinRow(3, ldrX + .46, .12, ldrZ - .18, 0, .18, wRoot, ldrTag);
    silkStrip(['3V3', 'GND', 'DO'], ldrX + .28, .105, ldrZ, .22, .56, false, wRoot, '#1e3a8a', '#fde047');
    addLabel('Light Sensor (LDR)', ldrX, .36, ldrZ - .48);
    const ldrP = pinFn('Light Sensor', 'DO');
    partDetails[ldrTag] = {
      title: 'Light Sensor Module (LDR Photoresistor)',
      pins: [
        ['VCC', 'ESP32 3.3V'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'],
        ['DO', ldrP ? `ESP32 GPIO${ldrP[2]} (RX0)` : 'Unmapped']
      ]
    };

    // ===== 2D. 5V VOLTAGE REGULATOR (L7805CV TO-220) =====
    const regX = 1.95, regZ = -2.95;
    const regTag = '5V Regulator (L7805CV)';
    bx(.58, .26, .42, 0x111827, regX, .15, regZ, wRoot, regTag);
    bx(.58, .38, .08, 0xcbd5e1, regX, .28, regZ - .22, wRoot, regTag, { metalness: .88, roughness: .25 }); // aluminum heatsink tab
    cy(.08, .10, 0x1e293b, regX, .34, regZ - .22, 'z', wRoot, regTag);
    const regPts = pinRow(3, regX - .18, .12, regZ + .34, .18, 0, wRoot, regTag);
    silkStrip(['IN', 'GND', '5V'], regX, .29, regZ, .54, .18, true, wRoot, '#111827', '#fde047');
    addLabel('5V Regulator (7805)', regX, .58, regZ - .44);
    partDetails[regTag] = {
      title: 'L7805CV 5V Voltage Regulator (TO-220)',
      pins: [['IN', 'Battery / Switch +7.4V'], ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'], ['5V OUT', 'Regulated 5.0V → ESP32 VIN & Sensors']]
    };

    // ===== 3. LEFT COLUMN: 2× HC-SR04 + 2× SG90 + OLED + MPU6050 =====
    function buildHCSR04(x, z, title, compName) {
      const err = faultHalo(x, z, 1.9, 1.15, compName);
      bx(1.65, .08, .92, 0x1d4ed8, x, .06, z, wRoot, compName, { roughness: .45 });
      [-.46, .46].forEach(dx => {
        cy(.30, .42, 0xd1d5db, x + dx, .29, z - .10, 'y', wRoot, compName, { metalness: .85, roughness: .2 });
        cy(.24, .43, 0x0f172a, x + dx, .295, z - .10, 'y', wRoot, compName, { roughness: .9 });
        cy(.09, .44, 0x94a3b8, x + dx, .298, z - .10, 'y', wRoot, compName, { metalness: .7 });
      });
      bx(.30, .10, .12, 0xcbd5e1, x, .14, z - .30, wRoot, compName, { metalness: .8 });
      const pts = pinRow(4, x - .27, .12, z + .40, .18, 0, wRoot, compName);
      silkStrip(['VCC', 'TRIG', 'ECHO', 'GND'], x, .105, z + .24, .78, .16, true, wRoot, '#1e3a8a', '#f8fafc');
      addLabel(title, x, .58, z - .52, err);
      const tP = pinFn(compName, 'TRIG'), eP = pinFn(compName, 'ECHO');
      partDetails[compName] = {
        title,
        pins: [
          ['VCC', '5V Rail (from L298N 5V)'],
          ['TRIG', tP ? `ESP32 GPIO${tP[2]}` : 'Unmapped'],
          ['ECHO', eP ? `ESP32 GPIO${eP[2]} (${HW.div ? 'via 1k/2k divider → 3.3V' : '⚠ NO DIVIDER'})` : 'Unmapped'],
          ['GND', HW.gnd ? 'Common GND' : 'MISSING GND']
        ]
      };
      return { vcc: pts[0], trig: pts[1], echo: pts[2], gnd: pts[3] };
    }

    function buildSG90(x, z, title, compName) {
      const err = faultHalo(x, z, 1.65, 1.0, compName);
      bx(1.05, .44, .58, 0x2563eb, x - .10, .24, z, wRoot, compName, { transparent: true, opacity: .88, roughness: .25 });
      bx(1.42, .08, .54, 0x1d4ed8, x - .10, .30, z, wRoot, compName);
      cy(.24, .22, 0x2563eb, x - .35, .54, z, 'y', wRoot, compName, { transparent: true, opacity: .88 });
      cy(.12, .12, 0xf8fafc, x - .35, .67, z, 'y', wRoot, compName);
      bx(.58, .05, .14, 0xf8fafc, x - .55, .69, z, wRoot, compName, { roughness: .3 });
      const pts = pinRow(3, x + .68, .10, z - .18, 0, .18, wRoot, compName);
      silkStrip(['5V', 'SIG', 'GND'], x + .50, .105, z, .22, .54, false, wRoot, '#1e3a8a', '#f8fafc');
      addLabel(title, x - .1, .74, z - .36, err);
      const sP = pinFn(compName, 'SIGNAL');
      partDetails[compName] = {
        title,
        pins: [
          ['5V', '5V Rail'],
          ['SIGNAL', sP ? `ESP32 GPIO${sP[2]} (50 Hz PWM)` : 'Unmapped'],
          ['GND', HW.gnd ? 'Common GND' : 'MISSING GND']
        ]
      };
      return { vcc: pts[0], sig: pts[1], gnd: pts[2] };
    }

    const sfPins  = buildHCSR04(-4.35, -3.25, 'HC-SR04 Front', 'HC-SR04 Front');
    const svfPins = buildSG90(-4.35, -1.70, 'SG90 Servo Front', 'Servo Front');
    const sbPins  = buildHCSR04(-4.35,  0.00, 'HC-SR04 Rear',  'HC-SR04 Rear');
    const svbPins = buildSG90(-4.35,  1.55, 'SG90 Servo Rear', 'Servo Rear');
    const slPins  = buildHCSR04(-6.45, -1.70, 'HC-SR04 Left (Side)',  'HC-SR04 Left');
    const srPins  = buildHCSR04(-6.45,  0.50, 'HC-SR04 Right (Side)', 'HC-SR04 Right');

    // SSD1306 OLED
    const oledTag = 'OLED SSD1306';
    const oledErr = faultHalo(-4.35, 3.05, 1.55, 1.38, 'OLED');
    bx(1.26, .08, 1.18, 0x1e40af, -4.35, .06, 3.05, wRoot, oledTag);
    const oledTex = makeCanvasTex(256, 128, (g, w, h) => {
      g.fillStyle = '#050911'; g.fillRect(0, 0, w, h);
      g.fillStyle = '#38bdf8'; g.font = 'bold 24px monospace';
      g.fillText('ESP32 TWIN', 22, 42);
      g.font = '18px monospace'; g.fillStyle = '#2fd3a0';
      g.fillText('I2C 0x3C OK', 22, 82);
    });
    const oledScr = new T.Mesh(new T.BoxGeometry(1.06, .04, .64), mat(0xffffff, { map: oledTex, roughness: .2 }));
    oledScr.position.set(-4.35, .12, 3.20); oledScr.userData.wPart = oledTag; clickMeshes.push(oledScr); wRoot.add(oledScr);
    const oledPts = pinRow(4, -4.62, .12, 2.55, .18, 0, wRoot, oledTag);
    silkStrip(['VCC', 'GND', 'SCL', 'SDA'], -4.35, .105, 2.74, .76, .16, true, wRoot, '#1e3a8a', '#f8fafc');
    addLabel('OLED SSD1306', -4.35, .36, 2.38, oledErr);
    const oSda = pinFn('OLED SSD1306', 'SDA'), oScl = pinFn('OLED SSD1306', 'SCL');
    partDetails[oledTag] = {
      title: 'SSD1306 OLED 128×64 (0x3C)',
      pins: [
        ['VCC', 'ESP32 3.3V'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'],
        ['SCL', oScl ? `ESP32 GPIO${oScl[2]} (I²C)` : 'Unmapped'],
        ['SDA', oSda ? `ESP32 GPIO${oSda[2]} (I²C)` : 'Unmapped']
      ]
    };

    // MPU6050 IMU
    const mpuTag = 'MPU6050';
    const mpuErr = faultHalo(-4.35, 4.45, 1.4, 1.0, 'MPU6050');
    bx(1.12, .07, .82, 0x1d4ed8, -4.35, .05, 4.45, wRoot, mpuTag);
    bx(.26, .05, .26, 0x0f172a, -4.35, .10, 4.52, wRoot, mpuTag);
    bx(.14, .05, .09, 0xd97706, -4.05, .10, 4.52, wRoot, mpuTag);
    const mpuPts = pinRow(4, -4.62, .11, 4.13, .18, 0, wRoot, mpuTag);
    silkStrip(['VCC', 'GND', 'SCL', 'SDA'], -4.35, .09, 4.30, .76, .15, true, wRoot, '#1e3a8a', '#f8fafc');
    addLabel('MPU6050 IMU', -4.35, .32, 3.98, mpuErr);
    const mSda = pinFn('MPU6050', 'SDA'), mScl = pinFn('MPU6050', 'SCL');
    partDetails[mpuTag] = {
      title: 'MPU6050 6-Axis IMU (0x68)',
      pins: [
        ['VCC', 'ESP32 3.3V'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND'],
        ['SCL', mScl ? `ESP32 GPIO${mScl[2]} (I²C)` : 'Unmapped'],
        ['SDA', mSda ? `ESP32 GPIO${mSda[2]} (I²C)` : 'Unmapped']
      ]
    };

    // ===== 4. RIGHT COLUMN: BATTERY + SWITCH + L298N + 4× TT MOTORS + BUZZER + LED + BUTTONS =====
    // 2x 18650 Battery Pack
    const batTag = 'Battery 2×18650';
    const batErr = faultHalo(3.45, -3.25, 2.15, 1.45, '*');
    bx(1.85, .24, 1.25, 0x1e293b, 3.45, .12, -3.25, wRoot, batTag, { roughness: .7 });
    [-.28, .28].forEach(dz => {
      cy(.24, 1.52, 0xdc2626, 3.45, .32, -3.25 + dz, 'x', wRoot, batTag, { roughness: .35 });
      cy(.12, .06, 0xe2e8f0, 4.25, .32, -3.25 + dz, 'x', wRoot, batTag, { metalness: .9 });
      cy(.14, .10, 0x94a3b8, 2.65, .32, -3.25 + dz, 'x', wRoot, batTag, { metalness: .85 });
    });
    const batPins = pinRow(2, 4.46, .12, -3.53, 0, .56, wRoot, batTag);
    silkStrip(['+7.4V', 'GND'], 4.24, .245, -3.25, .32, .88, false, wRoot, '#1e293b', '#fca5a5');
    addLabel('Battery 2×18650 (7.4V)', 3.45, .64, -3.95, batErr);
    partDetails[batTag] = {
      title: '2× 18650 Li-Ion Pack (7.4V)',
      pins: [['+7.4V', 'Power Switch IN'], ['− GND', HW.gnd ? 'Common GND Bus' : 'DISCONNECTED']]
    };

    // Power Switch
    const swTag = 'Power Switch';
    bx(.82, .22, .48, 0x1e293b, 5.85, .12, -3.25, wRoot, swTag);
    bx(1.06, .04, .44, 0x475569, 5.85, .24, -3.25, wRoot, swTag, { metalness: .8 });
    bx(.24, .22, .24, 0xdc2626, 5.72, .34, -3.25, wRoot, swTag);
    const swPts = pinRow(2, 5.38, .12, -3.25, .94, 0, wRoot, swTag);
    silkStrip(['IN', 'OUT'], 5.85, .265, -3.44, .90, .14, true, wRoot, '#1e293b', '#f8fafc');
    addLabel('Power Switch', 5.85, .56, -3.62);
    partDetails[swTag] = {
      title: 'Main Power Slide Switch',
      pins: [['IN', 'Battery +7.4V'], ['OUT', 'L298N 12V Supply Terminal']]
    };

    // L298N Motor Driver
    const l2Tag = 'L298N';
    const l2Err = faultHalo(3.45, -0.5, 2.45, 2.45, 'L298N');
    bx(2.15, .09, 2.15, 0x991b1b, 3.45, .06, -0.5, wRoot, l2Tag, { roughness: .42 });
    bx(.95, .14, .72, 0x0f172a, 3.45, .18, -1.02, wRoot, l2Tag, { metalness: .6 });
    for (let f = -3; f <= 3; f++) bx(.07, .55, .72, 0x1e293b, 3.45 + f * .13, .48, -1.02, wRoot, l2Tag, { metalness: .65 });
    bx(.26, .10, .24, 0x0f172a, 3.60, .14, -.30, wRoot, l2Tag);
    cy(.16, .28, 0x1e293b, 3.00, .24, -.28, 'y', wRoot, l2Tag);
    cy(.16, .28, 0x1e293b, 3.77, .24, .10, 'y', wRoot, l2Tag);

    const l2Pwr     = screwTerm(3, 2.95, .20, .35, .24, wRoot, l2Tag); // 12V, GND, 5V
    const out12     = screwTerm(2, 4.36, .20, -1.05, .26, wRoot, l2Tag);
    const out34     = screwTerm(2, 4.36, .20,  0.05, .26, wRoot, l2Tag);
    const l2CtrlPts = pinRow(6, 2.46, .12, -.92, 0, .18, wRoot, l2Tag); // ENA, IN1, IN2, IN3, IN4, ENB
    silkStrip(['ENA', 'IN1', 'IN2', 'IN3', 'IN4', 'ENB'], 2.66, .11, -.47, .24, 1.08, false, wRoot, '#7f1d1d', '#fee2e2');
    silkStrip(['12V', 'GND', '5V'], 3.22, .11, .35, .22, .72, false, wRoot, '#7f1d1d', '#fee2e2');
    silkStrip(['OUT1', 'OUT2'], 4.10, .11, -1.05, .24, .52, false, wRoot, '#7f1d1d', '#fde68a');
    silkStrip(['OUT3', 'OUT4'], 4.10, .11,  0.05, .24, .52, false, wRoot, '#7f1d1d', '#fde68a');
    addLabel('L298N Motor Driver', 3.45, .86, -1.65, l2Err);
    partDetails[l2Tag] = {
      title: 'L298N Dual H-Bridge Driver',
      pins: [
        ...['ENA (PWM)', 'IN1', 'IN2', 'IN3', 'IN4', 'ENB (PWM)'].map(p => [p, (r => r ? `ESP32 GPIO${r[2]}` : '?')(pinFn('L298N', p))]),
        ['12V', 'Power Switch OUT (7.4V)'],
        ['5V OUT', 'ESP32 VIN + 5V Rail'],
        ['OUT1/2', 'Motor FL & RL (Parallel)'],
        ['OUT3/4', 'Motor FR & RR (Parallel)']
      ]
    };

    // 4x Yellow TT DC Geared Motors
    function buildTTMotor(x, z, label, sideTag) {
      bx(1.02, .40, .54, 0xeab308, x - .32, .22, z, wRoot, label, { roughness: .35, metalness: .08 });
      cy(.12, .62, 0xf8fafc, x - .48, .22, z, 'z', wRoot, label);
      cy(.20, .74, 0xcbd5e1, x + .54, .22, z, 'x', wRoot, label, { metalness: .82, roughness: .25 });
      bx(.14, .34, .34, 0xf1f5f9, x + .94, .22, z, wRoot, label);
      const t1 = [x + 1.06, .28, z - .10];
      const t2 = [x + 1.06, .28, z + .10];
      bx(.12, .04, .05, 0xb45309, t1[0] - .05, t1[1], t1[2], wRoot, label, { metalness: .9 });
      bx(.12, .04, .05, 0xb45309, t2[0] - .05, t2[1], t2[2], wRoot, label, { metalness: .9 });
      addLabel(label, x + .1, .50, z - .34);
      partDetails[label] = {
        title: `${label} (3–6V DC Geared)`,
        pins: [['+', sideTag === 'L' ? 'L298N OUT1 (Parallel)' : 'L298N OUT3 (Parallel)'], ['−', sideTag === 'L' ? 'L298N OUT2 (Parallel)' : 'L298N OUT4 (Parallel)']]
      };
      return { a: t1, b: t2 };
    }

    const mFL = buildTTMotor(6.45, -1.75, 'Motor FL (TT)', 'L');
    const mRL = buildTTMotor(6.45, -0.80, 'Motor RL (TT)', 'L');
    const mFR = buildTTMotor(6.45,  0.25, 'Motor FR (TT)', 'R');
    const mRR = buildTTMotor(6.45,  1.20, 'Motor RR (TT)', 'R');

    // Parallel motor wires with visible junction balls
    const jA1 = [5.10, .30, out12[0][2]], jA2 = [5.28, .26, out12[1][2]];
    const jB1 = [5.10, .30, out34[0][2]], jB2 = [5.28, .26, out34[1][2]];
    trace([out12[0], [5.10, out12[0][1], out12[0][2]], jA1, [5.10, .30, mFL.a[2]], [mFL.a[0], .30, mFL.a[2]], mFL.a], C.motA, 'L298N OUT1', 'Motor FL (+)', 'Parallel Left (+)', .022);
    trace([jA1, [5.10, .30, mRL.a[2]], [mRL.a[0], .30, mRL.a[2]], mRL.a], C.motA, 'L298N OUT1', 'Motor RL (+)', 'Parallel Left (+)', .022);
    trace([out12[1], [5.28, out12[1][1], out12[1][2]], jA2, [5.28, .26, mFL.b[2]], [mFL.b[0], .26, mFL.b[2]], mFL.b], C.motB, 'L298N OUT2', 'Motor FL (−)', 'Parallel Left (−)', .022);
    trace([jA2, [5.28, .26, mRL.b[2]], [mRL.b[0], .26, mRL.b[2]], mRL.b], C.motB, 'L298N OUT2', 'Motor RL (−)', 'Parallel Left (−)', .022);

    trace([out34[0], [5.10, out34[0][1], out34[0][2]], jB1, [5.10, .30, mFR.a[2]], [mFR.a[0], .30, mFR.a[2]], mFR.a], C.motA, 'L298N OUT3', 'Motor FR (+)', 'Parallel Right (+)', .022);
    trace([jB1, [5.10, .30, mRR.a[2]], [mRR.a[0], .30, mRR.a[2]], mRR.a], C.motA, 'L298N OUT3', 'Motor RR (+)', 'Parallel Right (+)', .022);
    trace([out34[1], [5.28, out34[1][1], out34[1][2]], jB2, [5.28, .26, mFR.b[2]], [mFR.b[0], .26, mFR.b[2]], mFR.b], C.motB, 'L298N OUT4', 'Motor FR (−)', 'Parallel Right (−)', .022);
    trace([jB2, [5.28, .26, mRR.b[2]], [mRR.b[0], .26, mRR.b[2]], mRR.b], C.motB, 'L298N OUT4', 'Motor RR (−)', 'Parallel Right (−)', .022);
    [jA1, jB1].forEach(p => junctionDot(p, C.motA));
    [jA2, jB2].forEach(p => junctionDot(p, C.motB));

    // Active Buzzer
    const bzTag = 'Active Buzzer';
    const bzErr = faultHalo(3.45, 2.05, 1.05, .90, 'Buzzer');
    cy(.32, .34, 0x111827, 3.45, .20, 2.05, 'y', wRoot, bzTag, { roughness: .45 });
    cy(.08, .35, 0x030712, 3.45, .21, 2.05, 'y', wRoot, bzTag);
    const bzPts = pinRow(2, 2.98, .12, 1.94, 0, .22, wRoot, bzTag);
    silkStrip(['+', '−'], 3.16, .08, 2.05, .18, .44, false, wRoot, '#111827', '#f8fafc');
    addLabel('Active Buzzer', 3.45, .44, 1.62, bzErr);
    const bzP = pinFn('Buzzer', '+');
    partDetails[bzTag] = {
      title: 'Active Proximity Buzzer',
      pins: [['+', bzP ? `ESP32 GPIO${bzP[2]}` : 'Unmapped'], ['−', HW.gnd ? 'Common GND' : 'MISSING GND']]
    };

    // Status LED + 220 Ohm Resistor
    const ledTag = 'LED + 220 Ω';
    const ledErr = faultHalo(3.45, 3.15, 1.35, .85, 'LED');
    cy(.14, .24, 0xdc2626, 3.72, .20, 3.15, 'y', wRoot, ledTag, { transparent: true, opacity: .88, emissive: 0x991b1b, emissiveIntensity: .5 });
    const ledSphere = new T.Mesh(new T.SphereGeometry(.14, 16, 12), mat(0xef4444, { transparent: true, opacity: .88, emissive: 0x991b1b }));
    ledSphere.position.set(3.72, .32, 3.15); ledSphere.userData.wPart = ledTag; clickMeshes.push(ledSphere); wRoot.add(ledSphere);
    resistor3D(3.25, .14, 3.06, Math.PI / 2, [0xdc2626, 0xdc2626, 0x78350f, 0xeab308], wRoot, ledTag);
    const ledPts = pinRow(2, 2.93, .12, 3.06, .95, .18, wRoot, ledTag);
    silkStrip(['+220Ω', '−'], 3.45, .06, 3.48, .82, .16, true, wRoot, '#111827', '#fca5a5');
    addLabel('LED + 220 Ω', 3.45, .50, 2.74, ledErr);
    const ledP = pinFn('LED', 'Anode');
    partDetails[ledTag] = {
      title: 'Status LED + 220 Ω Resistor',
      pins: [['Anode (+)', ledP ? `ESP32 GPIO${ledP[2]} (via 220 Ω)` : 'Unmapped'], ['Cathode (−)', HW.gnd ? 'Common GND' : 'MISSING GND']]
    };

    // 2x Push Buttons
    const btTag = 'Push Buttons ×2';
    const btErr = faultHalo(3.45, 4.35, 1.5, 1.1, 'Button');
    [0, 1].forEach(idx => {
      const bz = 4.08 + idx * .54;
      bx(.38, .12, .38, 0x1e293b, 3.45, .08, bz, wRoot, btTag);
      bx(.32, .05, .32, 0xcbd5e1, 3.45, .16, bz, wRoot, btTag, { metalness: .8 });
      cy(.10, .12, 0x22c55e, 3.45, .22, bz, 'y', wRoot, btTag);
    });
    const btOutPts = pinRow(2, 2.98, .12, 4.08, 0, .54, wRoot, btTag);
    const btGndPts = pinRow(2, 3.92, .12, 4.08, 0, .54, wRoot, btTag);
    silkStrip(['B1', 'B2'], 3.16, .08, 4.35, .18, .92, false, wRoot, '#111827', '#86efac');
    addLabel('Push Buttons ×2', 3.45, .38, 3.72, btErr);
    const b1P = pinFn('Button 1', 'OUT'), b2P = pinFn('Button 2', 'OUT');
    partDetails[btTag] = {
      title: 'Push Buttons ×2',
      pins: [
        ['Button 1 OUT', b1P ? `ESP32 GPIO${b1P[2]}` : 'Unmapped'],
        ['Button 2 OUT', b2P ? `ESP32 GPIO${b2P[2]}` : 'Unmapped'],
        ['GND', HW.gnd ? 'Common GND' : 'MISSING GND']
      ]
    };

    // ===== 5. POWER & COMMON GROUND BUS =====
    trace([batPins[0], [batPins[0][0], .26, batPins[0][2]], [swPts[0][0], .26, swPts[0][2]], swPts[0]], C.v5, 'Battery +7.4V', 'Power Switch IN', '7.4 V Power');
    trace([swPts[1], [swPts[1][0], .30, -2.3], [2.45, .30, -2.3], [2.45, .30, l2Pwr[0][2]], l2Pwr[0]], C.v5, 'Power Switch OUT', 'L298N 12V Terminal', '7.4 V Motor Supply');
    // Power Switch OUT -> 7805 Voltage Regulator IN
    trace([[2.45, .30, -2.3], [regPts[0][0], .30, -2.3], regPts[0]], C.v5, 'Power Switch OUT', 'L7805CV Regulator IN', '7.4 V Unregulated Input');
    junctionDot([2.45, .30, -2.3], C.v5);

    const gndBusZ = 5.65;
    if (HW.gnd) {
      // Main Common GND Trunk along bottom + right + left
      trace([batPins[1], [4.75, .16, batPins[1][2]], [4.75, .14, gndBusZ], [-3.25, .14, gndBusZ]], C.gnd, 'Battery −', 'Common GND Bus', 'Common Ground', .028);
      trace([l2Pwr[1], [2.15, .20, l2Pwr[1][2]], [2.15, .14, gndBusZ]], C.gnd, 'L298N GND', 'Common GND Bus', 'Common Ground');
      trace([espPos['GND_L'], [-1.15, .18, espPos['GND_L'][2]], [-1.15, .14, gndBusZ]], C.gnd, 'ESP32 GND', 'Common GND Bus', 'Common Ground');
      trace([espPos['GND_R'], [1.15, .18, espPos['GND_R'][2]], [1.15, .14, gndBusZ]], C.gnd, 'ESP32 GND', 'Common GND Bus', 'Common Ground');
      trace([ltPts[1], [ltPts[1][0], .18, gndBusZ]], C.gnd, 'Line Track GND', 'Common GND Bus', 'Common Ground');
      trace([ldrPts[1], [-2.0, .18, ldrPts[1][2]], [-2.0, .14, gndBusZ]], C.gnd, 'Light Sensor GND', 'Common GND Bus', 'Common Ground');
      trace([camPts[1], [camPts[1][0], .22, camPts[1][2]], [-1.15, .22, camPts[1][2]], [-1.15, .18, espPos['GND_L'][2]]], C.gnd, 'Robot Cam GND', 'Common GND', 'Common Ground');
      trace([regPts[1], [regPts[1][0], .22, -2.15], [2.15, .22, -2.15], [2.15, .20, l2Pwr[1][2]]], C.gnd, 'L7805CV GND', 'Common GND', 'Common Ground');
      trace([hcPts[1], [hcPts[1][0], .22, hcPts[1][2]], [2.15, .22, hcPts[1][2]], [2.15, .22, -2.15]], C.gnd, 'HC-05 Bluetooth GND', 'Common GND', 'Common Ground');
    } else {
      trace([batPins[1], [4.75, .26, batPins[1][2]], [4.75, .26, 1.5]], C.err, 'Battery −', 'DISCONNECTED', '✖ NO COMMON GROUND', .03);
      addLabel('✖ NO COMMON GND', 0, .45, gndBusZ, true);
    }

    // Left peripherals GND to trunk (-3.25) & outer left trunk (-5.45)
    trace([[-3.25, .14, sfPins.gnd[2]], [-3.25, .14, gndBusZ]], C.gnd, 'Left GND Trunk', 'Common GND Bus', 'Common Ground', .024, false);
    [[sfPins.gnd, 'HC-SR04 Front'], [svfPins.gnd, 'Servo Front'], [sbPins.gnd, 'HC-SR04 Rear'], [svbPins.gnd, 'Servo Rear'], [oledPts[1], 'OLED'], [mpuPts[1], 'MPU6050']].forEach(([pt, nm]) => {
      trace([pt, [pt[0], .18, pt[2]], [-3.25, .18, pt[2]], [-3.25, .14, pt[2]]], C.gnd, `${nm} GND`, 'Common GND Bus', 'Common Ground');
      junctionDot([-3.25, .14, pt[2]], C.gnd);
    });
    trace([[-5.45, .14, slPins.gnd[2]], [-5.45, .14, gndBusZ], [-3.25, .14, gndBusZ]], C.gnd, 'Side US GND Trunk', 'Common GND Bus', 'Common Ground', .024, false);
    [[slPins.gnd, 'HC-SR04 Left'], [srPins.gnd, 'HC-SR04 Right']].forEach(([pt, nm]) => {
      trace([pt, [pt[0], .18, pt[2]], [-5.45, .18, pt[2]], [-5.45, .14, pt[2]]], C.gnd, `${nm} GND`, 'Common GND Bus', 'Common Ground');
      junctionDot([-5.45, .14, pt[2]], C.gnd);
    });
    // Right peripherals GND to trunk (4.75)
    [[bzPts[1], 'Buzzer'], [ledPts[1], 'LED'], [btGndPts[0], 'Button 1'], [btGndPts[1], 'Button 2']].forEach(([pt, nm]) => {
      trace([pt, [pt[0], .18, pt[2]], [4.75, .18, pt[2]], [4.75, .14, pt[2]]], C.gnd, `${nm} GND`, 'Common GND Bus', 'Common Ground');
      junctionDot([4.75, .14, pt[2]], C.gnd);
    });

    // 5V Rail: L7805CV 5V OUT + L298N 5V OUT -> ESP32 VIN + HC-05 + Left 5V Trunk (-3.05)
    const p5TrunkX = -3.05;
    routePin(regPts[2], espPos['VIN'], 1.48, .34, C.v5, 'L7805CV 5V OUT', 'ESP32 VIN', '5 V Regulated Power');
    routePin(l2Pwr[2], espPos['VIN'], 1.48, .38, C.v5, 'L298N 5V OUT', 'ESP32 VIN', '5 V Regulated Power');
    trace([hcPts[0], [hcPts[0][0], .36, hcPts[0][2]], [1.48, .36, hcPts[0][2]], [1.48, .36, espPos['VIN'][2]]], C.v5, '5 V Rail', 'HC-05 Bluetooth VCC', '5 V Power');
    trace([espPos['VIN'], [espPos['VIN'][0], .42, espPos['VIN'][2]], [p5TrunkX, .42, -2.55], [p5TrunkX, .36, svbPins.vcc[2]]], C.v5, 'ESP32 VIN (5V)', 'Left 5V Rail', '5 V Power Trunk');
    [[sfPins.vcc, 'HC-SR04 Front'], [svfPins.vcc, 'Servo Front'], [sbPins.vcc, 'HC-SR04 Rear'], [svbPins.vcc, 'Servo Rear']].forEach(([pt, nm]) => {
      trace([[p5TrunkX, .36, pt[2]], [pt[0], .36, pt[2]], pt], C.v5, '5 V Rail', `${nm} VCC`, '5 V Power');
      junctionDot([p5TrunkX, .36, pt[2]], C.v5);
    });
    [[slPins.vcc, 'HC-SR04 Left'], [srPins.vcc, 'HC-SR04 Right']].forEach(([pt, nm]) => {
      trace([[p5TrunkX, .40, pt[2]], [pt[0], .40, pt[2]], pt], C.v5, '5 V Rail', `${nm} VCC`, '5 V Power');
      junctionDot([p5TrunkX, .40, pt[2]], C.v5);
    });

    // 3.3V Rail: ESP32 3V3 -> Camera, OLED, MPU6050
    const p3TrunkX = -2.80;
    trace([espPos['3V3'], [espPos['3V3'][0], .32, espPos['3V3'][2]], [p3TrunkX, .32, espPos['3V3'][2]], [p3TrunkX, .32, mpuPts[0][2]], [mpuPts[0][0], .32, mpuPts[0][2]], mpuPts[0]], C.v3, 'ESP32 3V3', 'MPU6050 VCC', '3.3 V Power');
    trace([[p3TrunkX, .32, oledPts[0][2]], [oledPts[0][0], .32, oledPts[0][2]], oledPts[0]], C.v3, 'ESP32 3V3', 'OLED VCC', '3.3 V Power');
    trace([[p3TrunkX, .32, espPos['3V3'][2]], [p3TrunkX, .32, camPts[0][2]], [camPts[0][0], .32, camPts[0][2]], camPts[0]], C.v3, 'ESP32 3V3', 'Robot Cam 3V3', '3.3 V Power');
    [espPos['3V3'][2], oledPts[0][2]].forEach(zPos => junctionDot([p3TrunkX, .32, zPos], C.v3));

    // ===== 6. DYNAMIC SIGNAL WIRES + 3D 1k/2k VOLTAGE DIVIDERS =====
    const sfT = pinFn('HC-SR04 Front', 'TRIG'), sfE = pinFn('HC-SR04 Front', 'ECHO');
    if (sfT) routePin(sfPins.trig, gPos(sfT[2], gSide(sfT[2])), 1.25, .48, C.dig, 'HC-SR04 Front TRIG', `ESP32 GPIO${sfT[2]}`, '3.3 V Trigger Output');
    if (sfE) {
      const dst = gPos(sfE[2], gSide(sfE[2]));
      if (HW.div) {
        const dx = -2.15, dz = -2.85;
        resistor3D(dx, .14, dz, Math.PI / 2, [0x78350f, 0x0f172a, 0xdc2626, 0xeab308], wRoot, 'Front ECHO R1 (1 kΩ)');
        resistor3D(dx + .34, .14, dz + .34, 0, [0xdc2626, 0x0f172a, 0xdc2626, 0xeab308], wRoot, 'Front ECHO R2 (2 kΩ)');
        trace([sfPins.echo, [sfPins.echo[0], .22, dz], [dx - .32, .14, dz]], C.echo, 'HC-SR04 Front ECHO (5V)', 'Divider R1 (1 kΩ)', '5 V Echo In');
        routePin([dx + .32, .14, dz], dst, -1.45, .30, C.echo, 'Divider Out (3.33V)', `ESP32 GPIO${sfE[2]}`, '3.33 V Divided Echo');
        trace([[dx + .34, .14, dz + .66], [-3.25, .14, dz + .66]], C.gnd, 'Front Divider R2 (2 kΩ)', 'Common GND', 'GND Return');
        addLabel('1k / 2k Divider', dx, .36, dz);
      } else {
        routePin(sfPins.echo, dst, -1.45, .52, C.err, 'HC-SR04 Front ECHO (5V)', `ESP32 GPIO${sfE[2]}`, '✖ NO DIVIDER (5V Overvoltage!)');
        addLabel('⚠ NO DIVIDER (5V!)', -2.15, .45, -2.85, true);
      }
    }

    const svfS = pinFn('Servo Front', 'SIGNAL');
    if (svfS) routePin(svfPins.sig, gPos(svfS[2], gSide(svfS[2])), 1.32, .45, C.pwm, 'SG90 Servo Front SIG', `ESP32 GPIO${svfS[2]}`, '50 Hz PWM');

    const sbT = pinFn('HC-SR04 Rear', 'TRIG'), sbE = pinFn('HC-SR04 Rear', 'ECHO');
    if (sbT) routePin(sbPins.trig, gPos(sbT[2], gSide(sbT[2])), 1.38, .50, C.dig, 'HC-SR04 Rear TRIG', `ESP32 GPIO${sbT[2]}`, '3.3 V Trigger Output');
    if (sbE) {
      const dst = gPos(sbE[2], gSide(sbE[2]));
      if (HW.div) {
        const dx = -2.15, dz = 0.40;
        resistor3D(dx, .14, dz, Math.PI / 2, [0x78350f, 0x0f172a, 0xdc2626, 0xeab308], wRoot, 'Rear ECHO R1 (1 kΩ)');
        resistor3D(dx + .34, .14, dz + .34, 0, [0xdc2626, 0x0f172a, 0xdc2626, 0xeab308], wRoot, 'Rear ECHO R2 (2 kΩ)');
        trace([sbPins.echo, [sbPins.echo[0], .22, dz], [dx - .32, .14, dz]], C.echo, 'HC-SR04 Rear ECHO (5V)', 'Divider R1 (1 kΩ)', '5 V Echo In');
        routePin([dx + .32, .14, dz], dst, -1.55, .32, C.echo, 'Divider Out (3.33V)', `ESP32 GPIO${sbE[2]}`, '3.33 V Divided Echo');
        trace([[dx + .34, .14, dz + .66], [-3.25, .14, dz + .66]], C.gnd, 'Rear Divider R2 (2 kΩ)', 'Common GND', 'GND Return');
        addLabel('1k / 2k Divider', dx, .36, dz);
      } else {
        routePin(sbPins.echo, dst, -1.55, .52, C.err, 'HC-SR04 Rear ECHO (5V)', `ESP32 GPIO${sbE[2]}`, '✖ NO DIVIDER (5V Overvoltage!)');
        addLabel('⚠ NO DIVIDER (5V!)', -2.15, .45, 0.40, true);
      }
    }

    const svbS = pinFn('Servo Rear', 'SIGNAL');
    if (svbS) routePin(svbPins.sig, gPos(svbS[2], gSide(svbS[2])), 1.44, .47, C.pwm, 'SG90 Servo Rear SIG', `ESP32 GPIO${svbS[2]}`, '50 Hz PWM');

    // Left & Right Side HC-SR04 Ultrasonics
    const slT = pinFn('HC-SR04 Left', 'TRIG'), slE = pinFn('HC-SR04 Left', 'ECHO');
    if (slT) routePin(slPins.trig, gPos(slT[2], gSide(slT[2])), 1.50, .58, C.dig, 'HC-SR04 Left TRIG', `ESP32 GPIO${slT[2]}`, 'Shared TRIG Bus');
    if (slE) routePin(slPins.echo, gPos(slE[2], gSide(slE[2])), -1.62, .56, C.echo, 'HC-SR04 Left ECHO', `ESP32 GPIO${slE[2]}`, 'Side US Left Echo (3.3V via divider)');

    const srT = pinFn('HC-SR04 Right', 'TRIG'), srE = pinFn('HC-SR04 Right', 'ECHO');
    if (srT) routePin(srPins.trig, gPos(srT[2], gSide(srT[2])), 1.58, .60, C.dig, 'HC-SR04 Right TRIG', `ESP32 GPIO${srT[2]}`, 'Shared TRIG Bus');
    if (srE) routePin(srPins.echo, gPos(srE[2], gSide(srE[2])), 1.70, .62, C.echo, 'HC-SR04 Right ECHO', `ESP32 GPIO${srE[2]}`, 'Side US Right Echo (3.3V via divider)');

    // I2C Bus (OLED + MPU6050)
    if (oScl) routePin(oledPts[2], gPos(oScl[2], gSide(oScl[2])), 1.56, .54, C.i2c, 'OLED SCL', `ESP32 GPIO${oScl[2]}`, 'I²C Clock');
    if (oSda) routePin(oledPts[3], gPos(oSda[2], gSide(oSda[2])), 1.64, .51, C.i2c, 'OLED SDA', `ESP32 GPIO${oSda[2]}`, 'I²C Data');
    if (mScl) routePin(mpuPts[2],  gPos(mScl[2], gSide(mScl[2])), 1.72, .57, C.i2c, 'MPU6050 SCL', `ESP32 GPIO${mScl[2]}`, 'I²C Clock');
    if (mSda) routePin(mpuPts[3],  gPos(mSda[2], gSide(mSda[2])), 1.80, .53, C.i2c, 'MPU6050 SDA', `ESP32 GPIO${mSda[2]}`, 'I²C Data');

    // L298N Control + PWM pins (clean lanes between ESP32 & L298N)
    [['ENA (PWM)', C.pwm], ['IN1', C.dig], ['IN2', C.dig], ['IN3', C.dig], ['IN4', C.dig], ['ENB (PWM)', C.pwm]].forEach(([nm, col], idx) => {
      const r = pinFn('L298N', nm);
      if (r) routePin(l2CtrlPts[idx], gPos(r[2], gSide(r[2])), -1.75 - idx * .09, .40 + idx * .025, col, `L298N ${nm}`, `ESP32 GPIO${r[2]}`, r[3].toUpperCase());
    });

    // Buzzer, LED, Buttons, HC-05 Bluetooth UART
    if (bzP)  routePin(bzPts[0], gPos(bzP[2], gSide(bzP[2])), 1.92, .42, C.dig, 'Active Buzzer (+)', `ESP32 GPIO${bzP[2]}`, 'Proximity Alarm');
    if (ledP) routePin(ledPts[0], gPos(ledP[2], gSide(ledP[2])), 2.00, .38, C.dig, 'Status LED (via 220 Ω)', `ESP32 GPIO${ledP[2]}`, 'Digital Output');
    if (b1P)  routePin(btOutPts[0], gPos(b1P[2], gSide(b1P[2])), -1.32, .44, C.echo, 'Button 1 OUT', `ESP32 GPIO${b1P[2]}`, 'Digital Input');
    if (b2P)  routePin(btOutPts[1], gPos(b2P[2], gSide(b2P[2])), gSide(b2P[2]) === 'L' ? -1.40 : 2.08, .46, C.echo, 'Button 2 OUT', `ESP32 GPIO${b2P[2]}`, 'Digital Input');
    if (hcTx) routePin(hcPts[2], gPos(hcTx[2], gSide(hcTx[2])), -1.22, .48, C.echo, 'HC-05 TXD', `ESP32 GPIO${hcTx[2]} (RX)`, 'Bluetooth UART 3.3V');
    if (hcRx) routePin(hcRx ? hcPts[3] : hcPts[3], gPos(hcRx[2], gSide(hcRx[2])),  1.22, .50, C.dig,  'HC-05 RXD', `ESP32 GPIO${hcRx[2]} (TX)`, 'Bluetooth UART 3.3V');

    // Line Track Sensor & Light Sensor (LDR)
    trace([ltPts[0], [ltPts[0][0], .36, 2.3], [1.48, .36, 2.3], [1.48, .36, espPos['VIN'][2]]], C.v5, '5 V Rail', 'Line Track VCC', '5 V Power');
    trace([[p3TrunkX, .32, mpuPts[0][2]], [p3TrunkX, .32, ldrPts[0][2]], ldrPts[0]], C.v3, 'ESP32 3V3', 'Light Sensor VCC', '3.3 V Power');
    if (ltL) routePin(ltPts[2], gPos(ltL[2], gSide(ltL[2])), -1.48, .44, C.echo, 'Line Track L', `ESP32 GPIO${ltL[2]}`, 'IR Line Input');
    if (ltC) routePin(ltPts[3], gPos(ltC[2], gSide(ltC[2])),  1.42, .46, C.echo, 'Line Track C', `ESP32 GPIO${ltC[2]}`, 'IR Line Input');
    if (ltR) routePin(ltPts[4], gPos(ltR[2], gSide(ltR[2])),  1.52, .48, C.echo, 'Line Track R', `ESP32 GPIO${ltR[2]}`, 'IR Line Input');
    if (ldrP) routePin(ldrPts[2], gPos(ldrP[2], gSide(ldrP[2])), 1.62, .50, C.echo, 'Light Sensor DO', `ESP32 GPIO${ldrP[2]}`, 'Ambient Light');
  };
})();
