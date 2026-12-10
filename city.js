/* ===== 3D CITY ENVIRONMENT: ROADS, BUILDINGS, CARS, PEDESTRIANS, TRAFFIC LIGHTS, LINE & LIGHT ===== */
(function () {
  const T = THREE;
  let envGroup = null;
  let ambientLight = null, sunLight = null;
  let buildings = [], cars = [], pedestrians = [], trafficLights = [], streetLamps = [];
  let tlTimer = 0, tlPhase = 0; // EW green/yellow, all-red, NS green/yellow, all-red
  let dayMode = true; // true = Day (85-95% lux), false = Night (12-18% lux)

  function mat(col, extra = {}) {
    return new T.MeshStandardMaterial({ color: col, roughness: .7, metalness: .15, ...extra });
  }

  function makeRoadTexture() {
    const c = document.createElement('canvas');
    c.width = 2048; c.height = 2048;
    const g = c.getContext('2d');
    const S = 2048; // maps [-15, +15] m (30m x 30m city)
    const mToPx = m => ((m + 15) / 30) * S;

    // Sidewalk / city block ground
    g.fillStyle = '#4b5563';
    g.fillRect(0, 0, S, S);

    // Draw a full 5x5 street grid over the expanded city.
    g.fillStyle = '#334155';
    const roads = [-12, -6, 0, 6, 12];
    const halfRoad = 1.15;
    for (const road of roads) {
      g.fillRect(mToPx(-15), mToPx(road - halfRoad), (30 / 30) * S, (2 * halfRoad / 30) * S);
      g.fillRect(mToPx(road - halfRoad), mToPx(-15), (2 * halfRoad / 30) * S, (30 / 30) * S);
    }

    // Crosswalks at every grid intersection.
    g.fillStyle = '#e5e7eb';
    for (const x of roads) for (const z of roads) {
      for (let k = -3; k <= 3; k++) {
        const off = k * .22;
        g.fillRect(mToPx(x - 1.45), mToPx(z + off - .06), (0.32 / 30) * S, (.12 / 30) * S);
        g.fillRect(mToPx(x + 1.13), mToPx(z + off - .06), (0.32 / 30) * S, (.12 / 30) * S);
        g.fillRect(mToPx(x + off - .06), mToPx(z - 1.45), (.12 / 30) * S, (0.32 / 30) * S);
        g.fillRect(mToPx(x + off - .06), mToPx(z + 1.13), (.12 / 30) * S, (0.32 / 30) * S);
      }
    }

    const tex = new T.CanvasTexture(c);
    tex.anisotropy = 4;
    return tex;
  }

  function buildBuilding(x, z, w, h, d, bodyCol) {
    const grp = new T.Group();
    const b = new T.Mesh(new T.BoxGeometry(w, h, d), mat(bodyCol, { roughness: .75, side: T.DoubleSide }));
    b.position.y = h / 2;
    b.castShadow = true; b.receiveShadow = true;
    grp.add(b);
    // Roof ledge
    const roof = new T.Mesh(new T.BoxGeometry(w + .04, .05, d + .04), mat(0x1f2937));
    roof.position.y = h + .025;
    grp.add(roof);
    // Window bands
    const winMats = [];
    const floors = Math.max(2, Math.floor(h / .32));
    for (let fl = 0; fl < floors; fl++) {
      const wy = .22 + fl * .30;
      if (wy > h - .12) break;
      const wm = new T.MeshStandardMaterial({ color: 0x93c5fd, emissive: 0xfde047, emissiveIntensity: 0.08, roughness: .2 });
      winMats.push(wm);
      const band1 = new T.Mesh(new T.BoxGeometry(w + .01, .11, d * .78), wm);
      band1.position.y = wy;
      const band2 = new T.Mesh(new T.BoxGeometry(w * .78, .11, d + .01), wm);
      band2.position.y = wy;
      grp.add(band1, band2);
    }
    grp.position.set(x, 0, z);
    envGroup.add(grp);
    buildings.push({ x, z, w, d, h, winMats, cls: 'building' });
  }

  function buildTree(x, z) {
    const grp = new T.Group();
    const trunk = new T.Mesh(new T.CylinderGeometry(.07, .10, .48, 8), mat(0x795548));
    trunk.position.y = .24;
    const crown = new T.Mesh(new T.ConeGeometry(.38, .85, 9), mat(0x16a34a, { roughness: .9 }));
    crown.position.y = .78;
    grp.add(trunk, crown);
    grp.position.set(x, 0, z);
    envGroup.add(grp);
    buildings.push({ x, z, w: .58, d: .58, h: 1.25, winMats: [], cls: 'tree' });
  }

  function buildCar(x, z, dirAngle, color, speed, laneAxis, minBound, maxBound) {
    const grp = new T.Group();
    const addBox = (w, h, d, col, px, py, pz, extra = {}) => {
      const mesh = new T.Mesh(new T.BoxGeometry(w, h, d), mat(col, extra));
      mesh.position.set(px, py, pz);
      grp.add(mesh);
      return mesh;
    };
    addBox(.50, .09, .27, 0x1f2937, 0, .11, 0);
    addBox(.30, .12, .265, color, .085, .17, 0, { metalness: .35, roughness: .38 });
    addBox(.18, .11, .265, color, -.16, .16, 0, { metalness: .35, roughness: .38 });
    addBox(.27, .13, .21, 0x1e293b, -.025, .27, 0, { metalness: .25, roughness: .24 });
    addBox(.19, .025, .18, 0x334155, -.025, .345, 0, { metalness: .35, roughness: .2 });
    addBox(.04, .055, .285, 0x94a3b8, .25, .13, 0, { metalness: .7, roughness: .28 });
    addBox(.04, .055, .285, 0x475569, -.25, .13, 0, { metalness: .7, roughness: .28 });
    for (const wx of [-.16, .16]) for (const wz of [-.145, .145]) {
      const wh = new T.Mesh(new T.CylinderGeometry(.052, .052, .035, 16), mat(0x111827, { roughness: .8 }));
      wh.rotation.x = Math.PI / 2;
      wh.position.set(wx, .07, wz);
      grp.add(wh);
      const hub = new T.Mesh(new T.CylinderGeometry(.024, .024, .037, 12), mat(0x94a3b8, { metalness: .75, roughness: .25 }));
      hub.rotation.x = Math.PI / 2;
      hub.position.set(wx, .07, wz);
      grp.add(hub);
    }
    const hlMat = new T.MeshStandardMaterial({ color: 0xfef08a, emissive: 0xfef08a, emissiveIntensity: .8 });
    const tlMat = new T.MeshStandardMaterial({ color: 0xef4444, emissive: 0xdc2626, emissiveIntensity: .65 });
    for (const wz of [-.085, .085]) {
      const hl = new T.Mesh(new T.BoxGeometry(.022, .035, .06), hlMat); hl.position.set(.245, .18, wz);
      const tl = new T.Mesh(new T.BoxGeometry(.022, .035, .06), tlMat); tl.position.set(-.245, .17, wz);
      grp.add(hl, tl);
    }
    grp.position.set(x, 0, z);
    grp.rotation.y = dirAngle;
    envGroup.add(grp);
    cars.push({ grp, x, z, th: dirAngle, w: .50, d: .29, h: .37, speed, v: speed, axis: laneAxis, minB: minBound, maxB: maxBound, cls: 'car' });
  }

  function buildPerson(x, z, shirtCol, axis, minB, maxB, speed, crossAxisGroup = null) {
    const grp = new T.Group();
    const pantsMat = mat(0x1e3a8a);
    const skinMat = mat(0xfdba74);
    const legL = new T.Group(), legR = new T.Group();
    for (const [leg, side] of [[legL, -.035], [legR, .035]]) {
      leg.position.set(0, .19, side);
      const limb = new T.Mesh(new T.CylinderGeometry(.018, .025, .16, 9), pantsMat);
      limb.position.y = -.08;
      leg.add(limb);
      const shoe = new T.Mesh(new T.BoxGeometry(.06, .025, .04), mat(0x111827));
      shoe.position.set(.012, -.16, 0);
      leg.add(shoe);
    }
    const torso = new T.Mesh(new T.CylinderGeometry(.045, .065, .17, 12), mat(shirtCol, { roughness: .72 }));
    torso.position.y = .27;
    const neck = new T.Mesh(new T.CylinderGeometry(.018, .018, .04, 10), skinMat);
    neck.position.y = .375;
    const head = new T.Mesh(new T.SphereGeometry(.052, 16, 12), skinMat);
    head.scale.set(1, 1.12, .96);
    head.position.y = .43;
    const hair = new T.Mesh(new T.SphereGeometry(.053, 14, 8, 0, Math.PI * 2, 0, Math.PI * .42), mat(0x30251f));
    hair.position.y = .45;
    const eye = new T.Mesh(new T.SphereGeometry(.006, 8, 8), mat(0x111827));
    eye.position.set(.047, .44, -.016);
    const armL = new T.Group(), armR = new T.Group();
    for (const [arm, side] of [[armL, -.07], [armR, .07]]) {
      arm.position.set(0, .33, side);
      const sleeve = new T.Mesh(new T.CylinderGeometry(.016, .022, .13, 9), mat(shirtCol));
      sleeve.position.y = -.055;
      arm.add(sleeve);
      const hand = new T.Mesh(new T.SphereGeometry(.018, 9, 8), skinMat);
      hand.position.y = -.12;
      arm.add(hand);
    }
    grp.add(legL, legR, torso, neck, head, hair, eye, armL, armR);
    grp.position.set(x, 0, z);
    envGroup.add(grp);
    pedestrians.push({
      grp, legL, legR, armL, armR, x, z, w: .18, d: .18, h: .49,
      axis, minB, maxB, speed, dir: x < 0 || z < 0 ? 1 : -1,
      crossAxisGroup, // 'EW' -> crosses EW street ONLY when EW light is RED; 'NS' -> crosses NS street ONLY when NS light is RED; null -> sidewalk patrol
      phase: Math.random() * 6, cls: 'person'
    });
  }

  function buildTrafficLight(x, z, rotY, axisGroup) {
    const grp = new T.Group();
    // Pole & arm
    const pole = new T.Mesh(new T.CylinderGeometry(.025, .03, .62, 12), mat(0x334155, { metalness: .7 }));
    pole.position.y = .31; pole.castShadow = true;
    grp.add(pole);
    // Signal housing
    const box = new T.Mesh(new T.BoxGeometry(.09, .26, .09), mat(0x111827, { side: T.DoubleSide }));
    box.position.y = .56; box.castShadow = true;
    grp.add(box);
    const mkLamp = (y, col) => {
      const m = new T.Mesh(new T.SphereGeometry(.028, 12, 10), new T.MeshStandardMaterial({ color: col, emissive: col, emissiveIntensity: .1 }));
      m.position.set(.042, y, 0);
      grp.add(m);
      return m;
    };
    const rLamp = mkLamp(.63, 0xff2222);
    const yLamp = mkLamp(.56, 0xfacc15);
    const gLamp = mkLamp(.49, 0x22c55e);

    grp.position.set(x, 0, z);
    grp.rotation.y = rotY;
    envGroup.add(grp);
    trafficLights.push({ grp, x, z, rotY, axisGroup, rLamp, yLamp, gLamp, state: 'GREEN', w: .14, d: .14, h: .70, cls: 'traffic_light' });
  }

  function buildStreetLamp(x, z) {
    const grp = new T.Group();
    const pole = new T.Mesh(new T.CylinderGeometry(.02, .025, .75, 10), mat(0x475569));
    pole.position.y = .375;
    const bulbMat = new T.MeshStandardMaterial({ color: 0xfef3c7, emissive: 0xfde68a, emissiveIntensity: .1 });
    const bulb = new T.Mesh(new T.SphereGeometry(.045, 10, 8), bulbMat);
    bulb.position.y = .76;
    grp.add(pole, bulb);
    grp.position.set(x, 0, z);
    envGroup.add(grp);
    streetLamps.push(bulbMat);
  }

  function updateTrafficLightsUI() {
    // EW green/yellow, all-red clearance, NS green/yellow, all-red clearance.
    for (const tl of trafficLights) {
      let st = 'RED';
      if (tl.axisGroup === 'EW') {
        if (tlPhase === 0) st = 'GREEN';
        else if (tlPhase === 1) st = 'YELLOW';
      } else {
        if (tlPhase === 3) st = 'GREEN';
        else if (tlPhase === 4) st = 'YELLOW';
      }
      tl.state = st;
      tl.rLamp.material.emissiveIntensity = st === 'RED' ? 1.8 : 0.08;
      tl.yLamp.material.emissiveIntensity = st === 'YELLOW' ? 1.8 : 0.08;
      tl.gLamp.material.emissiveIntensity = st === 'GREEN' ? 1.8 : 0.08;
    }
  }

  window.initCityScene = function (sc, hemi, dirL) {
    ambientLight = hemi;
    sunLight = dirL;
    if (envGroup) sc.remove(envGroup);
    envGroup = new T.Group();
    sc.add(envGroup);
    buildings = []; cars = []; pedestrians = []; trafficLights = []; streetLamps = [];

    // 30m x 30m city with a five-by-five street grid.
    const floor = new T.Mesh(new T.PlaneGeometry(30, 30), new T.MeshStandardMaterial({ map: makeRoadTexture(), roughness: .88 }));
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = .0005;
    floor.receiveShadow = true;
    envGroup.add(floor);

    // Buildings and small parks fill the blocks between avenues.
    const blockCenters = [-9, -3, 3, 9];
    const buildingColors = [0x64748b, 0x475569, 0x526071, 0x6b7280, 0x57534e, 0x4b5563];
    let buildingIndex = 0;
    for (const x of blockCenters) for (const z of blockCenters) {
      const color = buildingColors[buildingIndex++ % buildingColors.length];
      const w = 2.0 + (buildingIndex % 3) * .25;
      const d = 1.8 + (buildingIndex % 2) * .3;
      const h = .9 + (buildingIndex % 4) * .22;
      buildBuilding(x, z, w, h, d, color);
      if (buildingIndex % 2 === 0) buildTree(x + (x > 0 ? -1.25 : 1.25), z + (z > 0 ? -1.15 : 1.15));
    }

    // Two signal poles at every grid junction; all crossings share a safe cycle.
    for (const x of ROAD_GRID) for (const z of ROAD_GRID) {
      buildTrafficLight(x + 1.35, z + 1.35, Math.PI, 'EW');
      buildTrafficLight(x - 1.35, z - 1.35, 0, 'NS');
    }

    // Streetlamps
    for (const [lx, lz] of [[-1.5, -1.5], [1.5, -1.5], [-1.5, 1.5], [1.5, 1.5], [-3.4, 1.4], [3.4, -1.4]]) {
      buildStreetLamp(lx, lz);
    }

    // Moving 3D Cars strictly in their own right-hand lanes & yielding at traffic lights + obstacles
    buildCar( 2.6, -0.58, Math.PI,      0xef4444, 0.36, 'x', -14.4, 14.4);
    buildCar(-0.58, 2.2, -Math.PI / 2,  0x3b82f6, 0.32, 'z', -14.4, 14.4);
    buildCar( 0.58, 2.6,  Math.PI / 2,  0xf59e0b, 0.32, 'z', -14.4, 14.4);
    buildCar( 1.4,  0.58, 0,            0x10b981, 0.34, 'x', -14.4, 14.4);
    buildCar(-6.2,  0.58, 0,            0x8b5cf6, 0.30, 'x', -14.4, 14.4);
    buildCar( 6.0, -0.58, Math.PI,      0x06b6d4, 0.31, 'x', -14.4, 14.4);
    buildCar( 0.58, 6.0,  Math.PI / 2,  0xf97316, 0.29, 'z', -14.4, 14.4);
    buildCar(-0.58,-6.0, -Math.PI / 2,  0xec4899, 0.30, 'z', -14.4, 14.4);
    buildCar( 6.0, -6.58, Math.PI,      0x14b8a6, 0.29, 'x', -14.4, 14.4);
    buildCar(-6.0,  6.58, 0,            0xf97316, 0.31, 'x', -14.4, 14.4);
    buildCar(12.58, 3.0,  Math.PI / 2,  0x8b5cf6, 0.28, 'z', -14.4, 14.4);
    buildCar(-12.58,-3.0, -Math.PI / 2, 0xeab308, 0.30, 'z', -14.4, 14.4);

    // Animated 3D Pedestrians:
    // Crosswalk walkers ONLY cross the street when the intersecting traffic light is RED!
    buildPerson(-1.28, -1.42, 0x22c55e, 'z', -1.42, 1.42, 0.48, 'EW'); // West crosswalk across EW avenue
    buildPerson( 1.28,  1.42, 0xe11d48, 'z', -1.42, 1.42, 0.48, 'EW'); // East crosswalk across EW avenue
    buildPerson(-1.42, -1.28, 0x38bdf8, 'x', -1.42, 1.42, 0.48, 'NS'); // North crosswalk across NS avenue
    buildPerson( 1.42,  1.28, 0xa855f7, 'x', -1.42, 1.42, 0.48, 'NS'); // South crosswalk across NS avenue
    // Sidewalk strollers (always stay safely off asphalt!)
    buildPerson(-2.4,   1.42, 0xfbbf24, 'x', -3.3, -1.55, 0.24, null);
    buildPerson( 2.4,  -1.42, 0xf472b6, 'x',  1.55, 3.3, 0.24, null);
    buildPerson(-7.4, -5.0, 0x14b8a6, 'x', -8.0, -5.3, 0.22);
    buildPerson( 7.4, -5.0, 0xf97316, 'x',  5.3,  8.0, 0.23);
    buildPerson(-7.4,  5.0, 0x8b5cf6, 'x', -8.0, -5.3, 0.22);
    buildPerson( 7.4,  5.0, 0xeab308, 'x',  5.3,  8.0, 0.23);
    buildPerson(-5.0, -7.4, 0xec4899, 'z', -8.0, -5.3, 0.22);
    buildPerson( 5.0, -7.4, 0x3b82f6, 'z', -8.0, -5.3, 0.23);
    buildPerson(-5.0,  7.4, 0xef4444, 'z',  5.3,  8.0, 0.22);
    buildPerson( 5.0,  7.4, 0x84cc16, 'z',  5.3,  8.0, 0.23);
    for (const x of [-12, -6, 0, 6]) for (const z of blockCenters) {
      buildPerson(x + 1.45, z, buildingColors[(Math.abs(x + z) | 0) % buildingColors.length], 'z', z - 1.0, z + 1.0, .19 + (Math.abs(x - z) % 3) * .02);
    }

    tlTimer = 1.5; tlPhase = 3;
    updateTrafficLightsUI();
    for (const c of cars) { c.initX = c.x; c.initZ = c.z; }
    for (const p of pedestrians) { p.initX = p.x; p.initZ = p.z; p.initDir = p.dir; }
  };

  window.resetCityEnv = function () {
    for (const c of cars) { c.x = c.initX; c.z = c.initZ; c.v = c.speed; if (c.grp) c.grp.position.set(c.x, 0, c.z); }
    for (const p of pedestrians) { p.x = p.initX; p.z = p.initZ; p.dir = p.initDir; if (p.grp) p.grp.position.set(p.x, 0, p.z); }
    tlTimer = 1.5; tlPhase = 3;
    updateTrafficLightsUI();
  };

  window.setCityVisible = function (vis) {
    if (envGroup) envGroup.visible = vis;
  };

  window.setDayNight = function (isDay) {
    dayMode = isDay;
    if (ambientLight) ambientLight.intensity = isDay ? 0.85 : 0.22;
    if (sunLight) sunLight.intensity = isDay ? 0.90 : 0.16;
    for (const bm of streetLamps) bm.emissiveIntensity = isDay ? 0.1 : 1.6;
    for (const b of buildings) for (const wm of b.winMats) wm.emissiveIntensity = isDay ? 0.08 : 0.95;
  };

  window.getAmbientLightPct = function () {
    return dayMode ? 88 : 14;
  };

  window.cycleTrafficLight = function () {
    tlPhase = (tlPhase + 1) % 6;
    tlTimer = 0;
    updateTrafficLightsUI();
  };

  window.stepCityEnv = function (dt, isCityScenario, robotState) {
    if (!isCityScenario || !envGroup) return;
    // Traffic light state machine
    tlTimer += dt;
    const dur = tlPhase === 1 || tlPhase === 4 ? 2.2 : (tlPhase === 2 || tlPhase === 5 ? 0.8 : 6.5);
    if (tlTimer >= dur) {
      tlTimer = 0;
      tlPhase = (tlPhase + 1) % 6;
      updateTrafficLightsUI();
    }

    const ewState = trafficLights.find(t => t.axisGroup === 'EW')?.state || 'GREEN';
    const nsState = trafficLights.find(t => t.axisGroup === 'NS')?.state || 'GREEN';

    // Move cars strictly in lane: obey traffic light stop lines AND yield to any car/robot ahead!
    for (let idx = 0; idx < cars.length; idx++) {
      const c = cars[idx];
      const fx = Math.cos(c.th), fz = -Math.sin(c.th);
      let hold = false;

      // 1) Stop at every junction when the car's direction has red or yellow.
      if (c.axis === 'x') {
        if (ROAD_GRID.some(z => Math.abs(c.z - z) < 1.2)) {
          const line = ROAD_GRID.filter(x => fx > 0 ? x >= c.x - .05 : x <= c.x + .05)
            .sort((a, b) => fx > 0 ? a - b : b - a)[0];
          if (line != null && (line - c.x) * Math.sign(fx) >= 0 && (line - c.x) * Math.sign(fx) < 1.45 && ewState !== 'GREEN') hold = true;
        }
      } else {
        if (ROAD_GRID.some(x => Math.abs(c.x - x) < 1.2)) {
          const line = ROAD_GRID.filter(z => fz > 0 ? z >= c.z - .05 : z <= c.z + .05)
            .sort((a, b) => fz > 0 ? a - b : b - a)[0];
          if (line != null && (line - c.z) * Math.sign(fz) >= 0 && (line - c.z) * Math.sign(fz) < 1.45 && nsState !== 'GREEN') hold = true;
        }
      }

      // 2) Safe following distance behind robot or another car ahead in lane
      const checkGap = (tx, tz, minGap) => {
        const dx = tx - c.x, dz = tz - c.z;
        const along = dx * fx + dz * fz;
        const side = Math.abs(-dx * fz + dz * fx);
        return along > 0.15 && along < minGap && side < 0.38;
      };
      if (!hold && robotState && checkGap(robotState.x, robotState.z, 0.85)) hold = true;
      if (!hold) {
        for (let j = 0; j < cars.length; j++) {
          if (j !== idx && checkGap(cars[j].x, cars[j].z, 0.90)) { hold = true; break; }
        }
      }

      const targetSpeed = hold ? 0 : c.speed;
      const rate = hold ? 1.2 : 0.55;
      c.v += Math.max(-rate * dt, Math.min(rate * dt, targetSpeed - c.v));
      if (c.axis === 'x') {
        c.x += fx * c.v * dt;
        if (c.x < c.minB) c.x = c.maxB;
        if (c.x > c.maxB) c.x = c.minB;
      } else {
        c.z += fz * c.v * dt;
        if (c.z < c.minB) c.z = c.maxB;
        if (c.z > c.maxB) c.z = c.minB;
      }
      c.grp.position.set(c.x, 0, c.z);
    }

    // Walk pedestrians with traffic-light discipline:
    // Crosswalk pedestrians wait on the sidewalk (|coord| >= 1.38) until traffic light is RED for that road!
    for (const p of pedestrians) {
      let shouldWalk = true;
      let mult = 1.0;
      if (p.crossAxisGroup) {
        const roadState = p.crossAxisGroup === 'EW' ? ewState : nsState;
        const posVal = p[p.axis];
        const inStreet = Math.abs(posVal) < 1.34;
        if (roadState === 'RED') {
          // Road cars stopped -> pedestrians cross back and forth safely
          shouldWalk = true;
        } else if (inStreet) {
          // Light turning/turned green -> hurry to exit street to nearest sidewalk side
          p.dir = posVal >= 0 ? 1 : -1;
          shouldWalk = true;
          mult = 1.45;
        } else {
          // Wait calmly at sidewalk edge facing the crosswalk
          shouldWalk = false;
          p.dir = posVal > 0 ? -1 : 1;
        }
      }

      if (shouldWalk) {
        p.phase += dt * 7 * mult;
        p[p.axis] += p.dir * p.speed * mult * dt;
        if (p[p.axis] >= p.maxB) { p[p.axis] = p.maxB; p.dir = -1; }
        if (p[p.axis] <= p.minB) { p[p.axis] = p.minB; p.dir = 1; }
        p.legL.rotation.z = Math.sin(p.phase) * 0.45;
        p.legR.rotation.z = -Math.sin(p.phase) * 0.45;
        p.armL.rotation.z = -Math.sin(p.phase) * 0.30;
        p.armR.rotation.z = Math.sin(p.phase) * 0.30;
      } else {
        p.legL.rotation.z = 0;
        p.legR.rotation.z = 0;
        p.armL.rotation.z = 0;
        p.armR.rotation.z = 0;
      }
      p.grp.position.set(p.x, 0, p.z);
      p.grp.rotation.y = p.axis === 'x' ? (p.dir > 0 ? 0 : Math.PI) : (p.dir > 0 ? -Math.PI / 2 : Math.PI / 2);
    }
  };

  // Return all city dynamic/static obstacles for physics, raycasting, and YOLO
  window.getCityEntities = function () {
    return [
      ...buildings.map(b => ({ x: b.x, z: b.z, w: b.w, d: b.d, h: b.h, cls: b.cls, vz: 0 })),
      ...cars.map(c => ({
        x: c.x, z: c.z,
        w: Math.abs(Math.cos(c.th)) > 0.7 ? c.w : c.d,
        d: Math.abs(Math.cos(c.th)) > 0.7 ? c.d : c.w,
        h: c.h, cls: 'car', vz: 1
      })),
      ...pedestrians.map(p => ({ x: p.x, z: p.z, w: p.w, d: p.d, h: p.h, cls: 'person', vz: 1 })),
      ...trafficLights.map(tl => ({ x: tl.x, z: tl.z, w: tl.w, d: tl.d, h: tl.h, cls: 'traffic_light', state: tl.state, vz: 0 }))
    ];
  };

  // Check if robot is approaching a traffic light stop zone ahead (1.42m..2.35m from center before crosswalk!)
  window.getAheadTrafficLight = function (S) {
    if (!trafficLights.length || !S) return { state: 'NONE', dist: 99 };
    const fx = Math.cos(S.th), fz = -Math.sin(S.th);
    const isEW = Math.abs(fx) >= Math.abs(fz);
    const cross = isEW ? S.z : S.x;
    if (!ROAD_GRID.some(value => Math.abs(cross - value) < 1.15)) return { state: 'NONE', dist: 99 };
    const coord = isEW ? S.x : S.z, direction = isEW ? fx : fz;
    const next = ROAD_GRID.filter(value => direction > 0 ? value >= coord - 1.55 : value <= coord + 1.55)
      .map(value => ({ value, dist: (value - coord) * Math.sign(direction) - 1.55 }))
      .filter(item => item.dist >= -.22).sort((a, b) => a.dist - b.dist)[0];
    if (!next || next.dist > 2.20) return { state: 'NONE', dist: 99 };
    const dist = Math.max(0, next.dist);
    const tl = trafficLights.find(t => t.axisGroup === (isEW ? 'EW' : 'NS'));
    return tl ? { state: tl.state, dist } : { state: 'NONE', dist: 99 };
  };

  function offsetRoadPath(points, amount = .58, closed = false) {
    if (points.length < 2) return points.map(point => ({ ...point }));
    const segmentCount = closed ? points.length : points.length - 1;
    const normals = Array.from({ length: segmentCount }, (_, i) => {
      const a = points[i], b = points[(i + 1) % points.length];
      const dx = b.x - a.x, dz = b.z - a.z, length = Math.hypot(dx, dz) || 1;
      return { x: -dz / length, z: dx / length };
    });
    return points.map((point, i) => {
      if (!closed && i === 0) return { ...point };
      let normal;
      if (!closed && i === points.length - 1) normal = normals[normals.length - 1];
      else {
        const previous = normals[(i - 1 + segmentCount) % segmentCount];
        const next = normals[i % segmentCount];
        const sx = previous.x + next.x, sz = previous.z + next.z;
        const sumLength = Math.hypot(sx, sz);
        if (sumLength < .05) normal = next;
        else {
          const mx = sx / sumLength, mz = sz / sumLength;
          const dot = mx * next.x + mz * next.z;
          const miter = Math.min(amount * 1.42, amount / Math.max(.5, dot));
          return { x: point.x + mx * miter, z: point.z + mz * miter };
        }
      }
      return { x: point.x + normal.x * amount, z: point.z + normal.z * amount };
    });
  }

  // The robot follows a lane offset from the road center; the yellow markings remain hidden.
  const ROUTES = {
    outer: offsetRoadPath([
      [-12, -12], [12, -12], [12, -6], [-12, -6], [-12, 0],
      [12, 0], [12, 6], [-12, 6], [-12, 12], [12, 12],
      [12, 6], [12, 0], [12, -6], [12, -12]
    ].map(([x, z]) => ({ x, z })), .58, true).map(point => [point.x, point.z])
  };

  let routeCursor = { name: null, segment: 0 };
  let cityGoal = null;

  const ROAD_GRID = [-12, -6, 0, 6, 12];
  function nearestRoadPoint(point) {
    let best = null;
    for (const x of ROAD_GRID) for (const z of ROAD_GRID) {
      for (const [a, b] of [
        [{ x, z }, { x: x === 12 ? x : ROAD_GRID[ROAD_GRID.indexOf(x) + 1], z }],
        [{ x, z }, { x, z: z === 12 ? z : ROAD_GRID[ROAD_GRID.indexOf(z) + 1] }]
      ]) {
        if (a.x === b.x && a.z === b.z) continue;
        const dx = b.x - a.x, dz = b.z - a.z, length = Math.hypot(dx, dz);
        const u = Math.max(0, Math.min(length, ((point.x - a.x) * dx + (point.z - a.z) * dz) / length));
        const p = { x: a.x + dx / length * u, z: a.z + dz / length * u };
        const distance = Math.hypot(point.x - p.x, point.z - p.z);
        if (!best || distance < best.distance) best = { a, b, u, length, point: p, distance };
      }
    }
    return best;
  }

  function roadNode(x, z) { return `${x},${z}`; }
  function shortestRoadPath(start, finish) {
    const startId = roadNode(start.x, start.z), finishId = roadNode(finish.x, finish.z);
    const distance = new Map([[startId, 0]]), previous = new Map(), remaining = new Set();
    for (const x of ROAD_GRID) for (const z of ROAD_GRID) remaining.add(roadNode(x, z));
    while (remaining.size) {
      let current = null, bestDistance = Infinity;
      for (const id of remaining) if ((distance.get(id) ?? Infinity) < bestDistance) {
        current = id; bestDistance = distance.get(id);
      }
      if (!current || current === finishId) break;
      remaining.delete(current);
      const [x, z] = current.split(',').map(Number);
      const neighbors = [];
      const xi = ROAD_GRID.indexOf(x), zi = ROAD_GRID.indexOf(z);
      if (xi > 0) neighbors.push({ x: ROAD_GRID[xi - 1], z });
      if (xi < ROAD_GRID.length - 1) neighbors.push({ x: ROAD_GRID[xi + 1], z });
      if (zi > 0) neighbors.push({ x, z: ROAD_GRID[zi - 1] });
      if (zi < ROAD_GRID.length - 1) neighbors.push({ x, z: ROAD_GRID[zi + 1] });
      for (const node of neighbors) {
        const id = roadNode(node.x, node.z), candidate = bestDistance + 6;
        if (candidate < (distance.get(id) ?? Infinity)) {
          distance.set(id, candidate); previous.set(id, current);
        }
      }
    }
    if (!distance.has(finishId)) return { distance: Infinity, nodes: [] };
    const nodes = [];
    for (let id = finishId; id; id = previous.get(id)) {
      const [x, z] = id.split(',').map(Number); nodes.push({ x, z });
      if (id === startId) break;
    }
    nodes.reverse();
    return { distance: distance.get(finishId), nodes };
  }

  function makeShortestCityPath(origin, destination) {
    const start = nearestRoadPoint(origin), goal = nearestRoadPoint(destination);
    const choices = [];
    for (const startNode of [start.a, start.b]) for (const goalNode of [goal.a, goal.b]) {
      const graph = shortestRoadPath(startNode, goalNode);
      const startOffset = Math.hypot(start.point.x - startNode.x, start.point.z - startNode.z);
      const goalOffset = Math.hypot(goal.point.x - goalNode.x, goal.point.z - goalNode.z);
      choices.push({ startNode, goalNode, graph, cost: start.distance + startOffset + graph.distance + goalOffset + goal.distance });
    }
    const sameSegment = start.a.x === goal.a.x && start.a.z === goal.a.z && start.b.x === goal.b.x && start.b.z === goal.b.z;
    if (sameSegment) choices.push({ graph: { nodes: [] }, cost: start.distance + goal.distance + Math.abs(start.u - goal.u), direct: true });
    choices.sort((a, b) => a.cost - b.cost);
    const best = choices[0];
    const path = [{ x: origin.x, z: origin.z }, start.point];
    if (!best.direct) {
      path.push(best.startNode);
      path.push(...best.graph.nodes.slice(1));
      path.push(best.goalNode);
    }
    path.push(goal.point);
    const lanePath = offsetRoadPath(path, .58, false);
    const cleanPath = lanePath.filter((point, index) => index === 0 || Math.hypot(point.x - lanePath[index - 1].x, point.z - lanePath[index - 1].z) > .001);
    return { path: cleanPath, snappedGoal: cleanPath[cleanPath.length - 1], distance: best.cost };
  }

  function projectCandidates(point, route) {
    const candidates = [];
    let traveled = 0;
    for (let i = 0; i < route.length; i++) {
      const [ax, az] = route[i], [bx, bz] = route[(i + 1) % route.length];
      const dx = bx - ax, dz = bz - az, len = Math.hypot(dx, dz) || 1;
      const u = Math.max(0, Math.min(len, ((point.x - ax) * dx + (point.z - az) * dz) / len));
      const x = ax + dx / len * u, z = az + dz / len * u;
      const distance = Math.hypot(point.x - x, point.z - z);
      candidates.push({ distance, segment: i, u, x, z, progress: traveled + u });
      traveled += len;
    }
    return candidates.map(candidate => ({ ...candidate, length: traveled }));
  }

  function projectToRoute(point, route) {
    return projectCandidates(point, route).reduce((best, candidate) => candidate.distance < best.distance ? candidate : best);
  }

  function routeLength(route) {
    return route.reduce((sum, a, i) => {
      const b = route[(i + 1) % route.length];
      return sum + Math.hypot(b[0] - a[0], b[1] - a[1]);
    }, 0);
  }

  function routePathToGoal(route, start, target, origin) {
    const path = [{ x: origin.x, z: origin.z }, { x: start.x, z: start.z }];
    let remaining = (target.progress - start.progress + start.length) % start.length;
    let segment = start.segment, progress = start.u;
    for (let i = 0; i <= route.length; i++) {
      const a = route[segment], b = route[(segment + 1) % route.length];
      const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
      const available = len - progress;
      if (remaining <= available) {
        path.push({ x: target.x, z: target.z });
        break;
      }
      path.push({ x: b[0], z: b[1] });
      remaining -= available;
      segment = (segment + 1) % route.length;
      progress = 0;
    }
    return path;
  }

  function pointAhead(route, segment, progressOnSegment, distance) {
    let index = segment, progress = progressOnSegment, remaining = distance;
    for (let i = 0; i < route.length; i++) {
      const a = route[index], b = route[(index + 1) % route.length];
      const len = Math.hypot(b[0] - a[0], b[1] - a[1]);
      const available = len - progress;
      if (remaining <= available) {
        const u = (progress + remaining) / len;
        return { x: a[0] + (b[0] - a[0]) * u, z: a[1] + (b[1] - a[1]) * u };
      }
      remaining -= available;
      index = (index + 1) % route.length;
      progress = 0;
    }
    return { x: route[index][0], z: route[index][1] };
  }

  function pointAheadOpen(path, segment, progressOnSegment, distance) {
    let index = segment, progress = progressOnSegment, remaining = distance;
    while (index < path.length - 1) {
      const a = path[index], b = path[index + 1];
      const len = Math.hypot(b.x - a.x, b.z - a.z);
      const available = Math.max(0, len - progress);
      if (remaining <= available || index === path.length - 2) {
        const u = Math.min(len, progress + remaining) / (len || 1);
        return { x: a.x + (b.x - a.x) * u, z: a.z + (b.z - a.z) * u };
      }
      remaining -= available;
      index++;
      progress = 0;
    }
    return path[path.length - 1];
  }

  window.setCityGoal = function (x, z, S) {
    const point = { x: Math.max(-14.8, Math.min(14.8, x)), z: Math.max(-14.8, Math.min(14.8, z)) };
    const result = makeShortestCityPath(S, point);
    const progress = result.path.slice(1).reduce((sum, p, i) => {
      const previous = result.path[i];
      return sum + Math.hypot(p.x - previous.x, p.z - previous.z);
    }, 0);
    cityGoal = {
      routeName: 'outer',
      path: result.path,
      x: result.snappedGoal.x,
      z: result.snappedGoal.z,
      progress
    };
    routeCursor = { name: 'goal', segment: 0 };
    return {
      routeName: 'outer',
      x: cityGoal.x,
      z: cityGoal.z,
      distance: result.distance,
      path: result.path
    };
  };

  window.clearCityGoal = function () {
    cityGoal = null;
    routeCursor = { name: null, segment: 0 };
  };

  window.getLaneGuidance = function (S, routeName = 'outer') {
    if (!S) return { active: false, headingErr: 0, cornerAng: 0, crossErr: 0, aheadDist: 9, aheadCls: '' };
    if (cityGoal && Math.hypot(S.x - cityGoal.x, S.z - cityGoal.z) < 0.38) {
      return { active: true, goalReached: true, goalDist: 0, headingErr: 0, cornerAng: 0, crossErr: 0, aheadDist: 9, aheadCls: '' };
    }
    if (cityGoal) routeName = cityGoal.routeName;
    const followingGoal = Boolean(cityGoal);
    const LANE_LOOP = followingGoal ? cityGoal.path : (ROUTES[routeName] || ROUTES.outer);
    const N = LANE_LOOP.length;
    const segmentCount = followingGoal ? N - 1 : N;
    const routeKey = followingGoal ? 'goal' : routeName;
    const nearestOpen = () => {
      let nearest = null;
      for (let i = 0; i < segmentCount; i++) {
        const a = LANE_LOOP[i], b = LANE_LOOP[i + 1];
        const dx = b.x - a.x, dz = b.z - a.z, len = Math.hypot(dx, dz) || 1;
        const u = Math.max(0, Math.min(len, ((S.x - a.x) * dx + (S.z - a.z) * dz) / len));
        const x = a.x + dx / len * u, z = a.z + dz / len * u;
        const distance = Math.hypot(S.x - x, S.z - z);
        if (!nearest || distance < nearest.distance) nearest = { segment: i, u, x, z, distance };
      }
      return nearest;
    };
    if (routeCursor.name !== routeKey) {
      const nearest = followingGoal ? nearestOpen() : projectToRoute(S, LANE_LOOP);
      routeCursor = { name: routeKey, segment: nearest.segment };
    }
    let segment = Math.max(0, Math.min(segmentCount - 1, routeCursor.segment));
    let ax, az, bx, bz;
    if (followingGoal) {
      ({ x: ax, z: az } = LANE_LOOP[segment]);
      ({ x: bx, z: bz } = LANE_LOOP[segment + 1]);
    } else {
      [ax, az] = LANE_LOOP[segment]; [bx, bz] = LANE_LOOP[(segment + 1) % N];
    }
    let dx = bx - ax, dz = bz - az, len = Math.hypot(dx, dz) || 1;
    let u = Math.max(0, Math.min(len, ((S.x - ax) * dx + (S.z - az) * dz) / len));
    let px = ax + dx / len * u, pz = az + dz / len * u;
    let crossErr = Math.hypot(S.x - px, S.z - pz);
    if (crossErr > 1.6) {
      const nearest = followingGoal ? nearestOpen() : projectToRoute(S, LANE_LOOP);
      segment = nearest.segment;
      routeCursor.segment = segment;
      if (followingGoal) {
        ({ x: ax, z: az } = LANE_LOOP[segment]); ({ x: bx, z: bz } = LANE_LOOP[segment + 1]);
      } else {
        [ax, az] = LANE_LOOP[segment]; [bx, bz] = LANE_LOOP[(segment + 1) % N];
      }
      dx = bx - ax; dz = bz - az; len = Math.hypot(dx, dz) || 1;
      u = nearest.u; px = nearest.x; pz = nearest.z; crossErr = nearest.distance;
    }
    if (len - u < 0.18 && crossErr < 0.4 && (!followingGoal || segment < segmentCount - 1)) {
      segment = followingGoal ? segment + 1 : (segment + 1) % N;
      routeCursor.segment = segment;
      if (followingGoal) {
        ({ x: ax, z: az } = LANE_LOOP[segment]); ({ x: bx, z: bz } = LANE_LOOP[segment + 1]);
      } else {
        [ax, az] = LANE_LOOP[segment]; [bx, bz] = LANE_LOOP[(segment + 1) % N];
      }
      dx = bx - ax; dz = bz - az; len = Math.hypot(dx, dz) || 1;
      u = Math.max(0, Math.min(len, ((S.x - ax) * dx + (S.z - az) * dz) / len));
      px = ax + dx / len * u; pz = az + dz / len * u;
      crossErr = Math.hypot(S.x - px, S.z - pz);
    }

    let goalDistance = 99;
    if (cityGoal) {
      let currentProgress = u;
      for (let i = 0; i < segment; i++) {
        const a = followingGoal ? LANE_LOOP[i] : { x: LANE_LOOP[i][0], z: LANE_LOOP[i][1] };
        const b = followingGoal ? LANE_LOOP[i + 1] : { x: LANE_LOOP[(i + 1) % N][0], z: LANE_LOOP[(i + 1) % N][1] };
        currentProgress += Math.hypot(b.x - a.x, b.z - a.z);
      }
      if (followingGoal) goalDistance = Math.max(0, cityGoal.progress - currentProgress);
      else {
        const total = routeLength(LANE_LOOP);
        goalDistance = (cityGoal.progress - currentProgress + total) % total;
      }
      if (Math.hypot(S.x - cityGoal.x, S.z - cityGoal.z) < 0.38 || goalDistance < 0.20) {
        return { active: true, goalReached: true, goalDist: 0, headingErr: 0, cornerAng: 0, crossErr, aheadDist: 9, aheadCls: '' };
      }
    }

    // A longer preview point avoids rapid heading flips from tiny position changes.
    const lookAhead = cityGoal ? Math.min(1.2, goalDistance) : 1.25;
    const target = followingGoal
      ? pointAheadOpen(LANE_LOOP, segment, u, lookAhead)
      : pointAhead(LANE_LOOP, segment, u, lookAhead);
    const lx = target.x, lz = target.z;

    const desiredTh = Math.atan2(-(lz - S.z), lx - S.x);
    const headingErr = Math.atan2(Math.sin(desiredTh - S.th), Math.cos(desiredTh - S.th));
    const crossTrack = (dx * (S.z - pz) - dz * (S.x - px)) / len;

    // Check forward lane corridor for ANY car or pedestrian directly in path (plus crosswalk pedestrians!)
    const fx = Math.cos(S.th), fz = -Math.sin(S.th);
    let aheadDist = 9, aheadCls = '';
    for (const c of cars) {
      const dx = c.x - S.x, dz = c.z - S.z;
      const along = dx * fx + dz * fz, side = Math.abs(-dx * fz + dz * fx);
      const halfLength = (Math.abs(fx) * c.w + Math.abs(fz) * c.d) / 2;
      const halfWidth = (Math.abs(fz) * c.w + Math.abs(fx) * c.d) / 2;
      const gap = along - halfLength - 0.38;
      if (along > 0 && gap < aheadDist && side < 0.17 + halfWidth + 0.16) { aheadDist = gap; aheadCls = 'car'; }
    }
    for (const p of pedestrians) {
      const dx = p.x - S.x, dz = p.z - S.z;
      const along = dx * fx + dz * fz, side = Math.abs(-dx * fz + dz * fx);
      const halfLength = (Math.abs(fx) * p.w + Math.abs(fz) * p.d) / 2;
      const halfWidth = (Math.abs(fz) * p.w + Math.abs(fx) * p.d) / 2;
      const gap = along - halfLength - 0.38;
      if (along > 0 && gap < aheadDist && side < 0.17 + halfWidth + 0.16) { aheadDist = gap; aheadCls = 'person'; }
    }

    return {
      active: true,
      seg: segment,
      crossErr,
      crossTrack,
      headingErr,
      cornerAng: Math.abs(headingErr),
      aheadDist: Math.max(0, aheadDist),
      aheadCls,
      goalDist: goalDistance
    };
  };

  // Simulated IR sensor track, not drawn on the road texture
  window.sampleLineTrack = function (S) {
    const fx = Math.cos(S.th), fz = -Math.sin(S.th);
    const lx = -Math.sin(S.th), lz = -Math.cos(S.th);
    function isOnLine(wx, wz) {
      return ROAD_GRID.some(value => Math.abs(wz - value - .58) < .045 || Math.abs(wz - value + .58) < .045 || Math.abs(wx - value - .58) < .045 || Math.abs(wx - value + .58) < .045) ? 1 : 0;
    }
    const baseX = S.x + fx * 0.145, baseZ = S.z + fz * 0.145;
    const l = isOnLine(baseX + lx * 0.032, baseZ + lz * 0.032);
    const c = isOnLine(baseX, baseZ);
    const r = isOnLine(baseX - lx * 0.032, baseZ - lz * 0.032);
    return { l, c, r, onLine: l || c || r };
  };
})();
