// Standalone static ANDURA 0.8.0-draft (palette v2.3) Three.js viewer for Motus.NET preplanned structural examples.
(function () {
  "use strict";

  // Unified structural element colours across all examples:
  // one tone for existing/installed structural members, one distinct tone for the carried/being-placed member.
  const ELEMENT_EXISTING = { body: 0xC2B493, accent: 0x998B6B };
  const ELEMENT_CARRIED  = { body: 0xC98B56, accent: 0x9E6538 };
  const CARRIED_ROLES = new Set(["rod_b", "carried"]);
  const elementTone = (role) => (CARRIED_ROLES.has(role) ? ELEMENT_CARRIED : ELEMENT_EXISTING);
  const PARKED_Z = -100; // elements parked below this are not present yet: drawn outline-only at design pose

  const qParams = new URLSearchParams(location.search);
  const qScale = parseFloat(qParams.get("scale") || "1");
  if (qScale >= 1 && qScale <= 2) document.documentElement.style.setProperty("--s", String(qScale));

  const css = getComputedStyle(document.documentElement);
  const tok = (name) => css.getPropertyValue(name).trim();
  const tokMs = (name) => parseFloat(tok(name)) || 0;

  function linCol(color) {
    return new THREE.Color(color).convertSRGBToLinear();
  }

  const PALETTE = {
    surface: tok("--andura-color-surface"),
    line: tok("--andura-color-line"),
    muted: tok("--andura-color-muted"),
    text: tok("--andura-color-text"),
    ultramarine: tok("--andura-color-ultramarine"),
    ultramarineText: tok("--andura-color-ultramarine-text"),
    face1: tok("--andura-color-3d-face-1"),
    base: tok("--andura-color-3d-base"),
    link: tok("--andura-color-3d-link"),
    joint: tok("--andura-color-3d-joint"),
    edge: tok("--andura-color-3d-edge"),
    detail: tok("--andura-color-3d-detail"),
    linkLine: tok("--andura-color-3d-link-line"),
    jointLine: tok("--andura-color-3d-joint-line"),
  };

  const CAM_DURATION = tokMs("--andura-motion-duration-camera");
  const reducedMotion = () => window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  const canvas = document.getElementById("gl");
  const elHeaderTitle = document.getElementById("header-title");
  const elPlay = document.getElementById("btn-play");
  const elPrev = document.getElementById("btn-prev");
  const elNext = document.getElementById("btn-next");
  const elPath = document.getElementById("btn-path");
  const elGradient = document.getElementById("btn-gradient");
  const elProps = document.getElementById("btn-props");
  const elGradientLegend = document.getElementById("gradient-legend");
  const elGradientMax = document.getElementById("gradient-max");
  const elScrubber = document.getElementById("scrubber");
  const elScrubberBox = document.getElementById("scrubber-box");
  const elSceneMenuWrap = document.getElementById("scene-menu-wrap");
  const elSceneMenuBtn = document.getElementById("scene-menu-btn");
  const elSceneMenuLabel = document.getElementById("scene-menu-label");
  const elSceneMenu = document.getElementById("scene-menu");
  const elTaskTrack = document.getElementById("task-track");
  const elPlayhead = document.getElementById("playhead");
  const elFrame = document.getElementById("frame-readout");
  const elStage = document.getElementById("stage-readout");
  const elPhase = document.getElementById("phase-readout");
  const elTask = document.getElementById("task-readout");
  const elTime = document.getElementById("time-readout");
  const elOverlay = document.getElementById("status-overlay");
  const elStatus = document.getElementById("status-text");
  const elClamps = document.getElementById("clamps");
  const elExampleBar = document.getElementById("example-bar");
  const elStructPills = document.getElementById("struct-pills");
  const viewBtns = Array.from(document.querySelectorAll("[data-view]"));
  const speedBtns = Array.from(document.querySelectorAll("[data-speed]"));

  let EXAMPLES = [];
  let exampleBtns = [];
  let clampEls = [];

  let DATA = null;
  let renderer = null;
  let scene = null;
  let camera = null;
  let sceneRoot = null;
  let linkMeshes = {};
  let rodGroups = {};
  let elementGroups = {};
  let propGroups = {};
  let deformableBeamGroups = {};
  let dynamicTargetRod = null;
  let cadCache = {};
  let livePills = { disp: null, props: null, reactions: null, moment: null };
  let pathGroup = null;
  let pathActiveLine = null;
  let framePositions = [];
  let taskSegments = [];
  let loadSeq = 0;
  let started = false;

  const STATE = {
    exampleId: null,
    idx: 0,
    playing: true,
    speed: 1,
    showPath: true,
    showGradient: true,
    showProps: true,
    acc: 0,
    lastTs: 0,
    activeView: "iso",
  };

  const CAM = {
    target: new THREE.Vector3(0.4, 0, 0.3),
    dist: 2.5,
    el: THREE.MathUtils.degToRad(24),
    az: THREE.MathUtils.degToRad(-135),
    home: null,
    tween: null,
  };

  const MIN_EL = THREE.MathUtils.degToRad(5);
  const MAX_EL = THREE.MathUtils.degToRad(89);
  const MIN_DIST = 0.4;
  const MAX_DIST = 24;

  function fmtTime(frameIdx, fps) {
    const s = Math.max(0, frameIdx / fps);
    const m = Math.floor(s / 60);
    const sec = Math.floor(s % 60);
    return String(m).padStart(2, "0") + ":" + String(sec).padStart(2, "0");
  }

  function extractTaskName(fr) {
    const lbl = String(fr.phaseLabel || "");
    const m = /^\[\d+\/\d+\]\s*([^·]+)/.exec(lbl);
    if (m) return m[1].trim();
    const st = String(fr.stage || "").trim();
    return st ? st.charAt(0).toUpperCase() + st.slice(1) : "Task";
  }

  function buildTaskSegments(data) {
    const tl = data.timeline || [];
    const u = data.uniqueFrames || [];
    const segs = [];
    for (let i = 0; i < tl.length; i++) {
      const fr = u[tl[i]];
      const lbl = String(fr.phaseLabel || "");
      const key = lbl.includes("·") ? lbl.split("·")[0].trim() : String(fr.stage || "");
      const name = extractTaskName(fr);
      const last = segs[segs.length - 1];
      if (last && last.key === key) {
        last.end = i + 1;
      } else {
        segs.push({ key, name, start: i, end: i + 1, el: null, fillEl: null });
      }
    }
    return segs;
  }

  function renderTaskTrack(segs) {
    elTaskTrack.innerHTML = "";
    for (const seg of segs) {
      const span = Math.max(1, seg.end - seg.start);
      const div = document.createElement("div");
      div.className = "task-seg";
      div.style.flexGrow = String(span);
      div.title = seg.name;

      const fill = document.createElement("div");
      fill.className = "task-seg-fill";
      div.appendChild(fill);

      const label = document.createElement("span");
      label.className = "task-seg-label";
      label.textContent = seg.name.toUpperCase();
      div.appendChild(label);

      elTaskTrack.appendChild(div);
      seg.el = div;
      seg.fillEl = fill;
    }
  }

  function makeCylElement(length, radius, role) {
    const tone = elementTone(role);
    const g = new THREE.Group();
    const solid = new THREE.Group();
    g.add(solid);

    const cylGeo = new THREE.CylinderGeometry(radius, radius, length, 40, 1, false);
    cylGeo.rotateZ(-Math.PI / 2);
    const bodyMat = new THREE.MeshStandardMaterial({
      color: linCol(tone.body),
      roughness: 0.90,
      metalness: 0.0,
    });
    solid.add(new THREE.Mesh(cylGeo, bodyMat));

    const ringMat = new THREE.MeshStandardMaterial({
      color: linCol(tone.accent),
      roughness: 0.88,
      metalness: 0.0,
    });
    const ringGeo = new THREE.TorusGeometry(radius + 0.0006, 0.0012, 8, 32);
    ringGeo.rotateY(Math.PI / 2);
    for (let x = -length * 0.40; x <= length * 0.401; x += Math.max(0.10, length * 0.35)) {
      const r = new THREE.Mesh(ringGeo, ringMat);
      r.position.x = x;
      solid.add(r);
    }

    // Outline-only twin (no solid fill) for missing / not-yet-present elements
    const ol = [];
    const seg = 36, hl = length / 2;
    for (const x of [-hl, hl]) {
      for (let k = 0; k < seg; k++) {
        const a0 = (k / seg) * Math.PI * 2, a1 = ((k + 1) / seg) * Math.PI * 2;
        ol.push(x, radius * Math.cos(a0), radius * Math.sin(a0), x, radius * Math.cos(a1), radius * Math.sin(a1));
      }
    }
    for (let k = 0; k < 4; k++) {
      const a0 = (k / 4) * Math.PI * 2;
      ol.push(-hl, radius * Math.cos(a0), radius * Math.sin(a0), hl, radius * Math.cos(a0), radius * Math.sin(a0));
    }
    const olGeo = new THREE.BufferGeometry();
    olGeo.setAttribute("position", new THREE.Float32BufferAttribute(ol, 3));
    const outline = new THREE.LineSegments(olGeo, new THREE.LineBasicMaterial({ color: linCol(tone.body) }));
    outline.visible = false;
    g.add(outline);

    g.userData = { solid, outline, bodyMat, ringMat, defaultRole: role };
    return g;
  }

  function makeBoxElement(size, role, expand) {
    const pad = expand || 0;
    const sx = size[0] + pad * 2;
    const sy = size[1] + pad * 2;
    const sz = size[2] + pad * 2;
    const isFixture = role === "fixture";
    const tone = isFixture ? { body: PALETTE.edge, accent: PALETTE.line } : elementTone(role);

    const g = new THREE.Group();
    g.matrixAutoUpdate = false;
    const solid = new THREE.Group();
    g.add(solid);

    const boxGeo = new THREE.BoxGeometry(sx, sy, sz);
    const bodyMat = new THREE.MeshStandardMaterial({
      color: linCol(tone.body),
      roughness: isFixture ? 0.92 : 0.84,
      metalness: isFixture ? 0.05 : 0.10,
      polygonOffset: true,
      polygonOffsetFactor: 1,
      polygonOffsetUnits: 1,
    });
    const mesh = new THREE.Mesh(boxGeo, bodyMat);
    solid.add(mesh);

    const edgeGeo = new THREE.EdgesGeometry(boxGeo);
    const solidEdges = new THREE.LineSegments(edgeGeo, new THREE.LineBasicMaterial({
      color: linCol(tone.accent),
      transparent: true,
      opacity: isFixture ? 0.45 : 0.65,
    }));
    solid.add(solidEdges);

    // Outline-only twin (no solid fill) for missing elements or Ultramarine target highlight
    const outline = new THREE.LineSegments(edgeGeo.clone(), new THREE.LineBasicMaterial({
      color: linCol(tone.body),
    }));
    outline.visible = false;
    g.add(outline);

    g.userData = { solid, outline, bodyMat, defaultRole: role };
    return g;
  }

  function setCylRole(g, role) {
    const tone = elementTone(role);
    g.userData.bodyMat.color.copy(linCol(tone.body));
    g.userData.ringMat.color.copy(linCol(tone.accent));
    g.userData.outline.material.color.copy(linCol(tone.body));
  }

  function makePropGroup(p) {
    const g = new THREE.Group();
    const base = new THREE.Vector3(p.base[0], p.base[1], p.base[2]);
    const top = new THREE.Vector3(p.top[0], p.top[1], p.top[2]);
    const h = Math.max(0.01, base.distanceTo(top));
    const mid = base.clone().add(top).multiplyScalar(0.5);

    const active = new THREE.Group();
    const shaftGeo = new THREE.CylinderGeometry(0.0055, 0.0055, h, 14);
    shaftGeo.rotateX(Math.PI / 2);
    const shaftMat = new THREE.MeshStandardMaterial({ color: linCol(PALETTE.detail), roughness: 0.84, metalness: 0.12 });
    const shaft = new THREE.Mesh(shaftGeo, shaftMat);
    shaft.position.copy(mid);
    active.add(shaft);

    const footGeo = new THREE.BoxGeometry(0.036, 0.036, 0.008);
    const footMat = new THREE.MeshStandardMaterial({ color: linCol(PALETTE.edge), roughness: 0.88, metalness: 0.08 });
    const foot = new THREE.Mesh(footGeo, footMat);
    foot.position.set(base.x, base.y, base.z + 0.004);
    active.add(foot);

    const collarGeo = new THREE.TorusGeometry(0.012, 0.0028, 10, 24);
    const collarMat = new THREE.MeshStandardMaterial({
      color: linCol(PALETTE.ultramarine),
      emissive: linCol(PALETTE.ultramarine),
      emissiveIntensity: 0.18,
      roughness: 0.65,
    });
    const collar = new THREE.Mesh(collarGeo, collarMat);
    collar.position.set(top.x, top.y, top.z - 0.014);
    active.add(collar);
    g.add(active);

    // Released prop: ghosted outline-only vertical hairline in PALETTE.line at 0.35 opacity
    const released = new THREE.Group();
    const lineGeo = new THREE.BufferGeometry();
    lineGeo.setAttribute("position", new THREE.Float32BufferAttribute([base.x, base.y, base.z, top.x, top.y, top.z], 3));
    const lineMat = new THREE.LineBasicMaterial({ color: linCol(PALETTE.line), transparent: true, opacity: 0.38 });
    released.add(new THREE.Line(lineGeo, lineMat));
    released.visible = false;
    g.add(released);

    g.userData = { active, released };
    return g;
  }

  // ANDURA-compatible sequential deflection color ramp:
  // 0.00 Neutral Ash #7A808A -> 0.35 Ultramarine #3A3CFF -> 0.72 Caution Amber #F0963A -> 1.00 Vermilion #E64A19
  const DEFL_STOPS = [
    { t: 0.00, r: 0x7A / 255, g: 0x80 / 255, b: 0x8A / 255 },
    { t: 0.35, r: 0x3A / 255, g: 0x3C / 255, b: 0xFF / 255 },
    { t: 0.72, r: 0xF0 / 255, g: 0x96 / 255, b: 0x3A / 255 },
    { t: 1.00, r: 0xE6 / 255, g: 0x4A / 255, b: 0x19 / 255 },
  ];
  const _tmpCol = new THREE.Color();

  function sampleDeflColorLinear(t) {
    const u = Math.max(0, Math.min(1, t));
    let a = DEFL_STOPS[0], b = DEFL_STOPS[DEFL_STOPS.length - 1];
    for (let k = 0; k < DEFL_STOPS.length - 1; k++) {
      if (u <= DEFL_STOPS[k + 1].t) {
        a = DEFL_STOPS[k];
        b = DEFL_STOPS[k + 1];
        break;
      }
    }
    const f = b.t > a.t ? (u - a.t) / (b.t - a.t) : 0;
    _tmpCol.setRGB(a.r + (b.r - a.r) * f, a.g + (b.g - a.g) * f, a.b + (b.b - a.b) * f).convertSRGBToLinear();
    return _tmpCol;
  }

  function makeDeformableBeam(cfg) {
    const g = new THREE.Group();
    // 1) Undeformed reference beam (subtle outline-only hairline)
    const refGeo = new THREE.BufferGeometry();
    const s = cfg.start, e = cfg.end;
    const r = cfg.radius || 0.015;
    const hlPts = [
      s[0], s[1], s[2], e[0], e[1], e[2],
      s[0], s[1], s[2] + r, e[0], e[1], e[2] + r,
      s[0], s[1], s[2] - r, e[0], e[1], e[2] - r,
    ];
    refGeo.setAttribute("position", new THREE.Float32BufferAttribute(hlPts, 3));
    const refMat = new THREE.LineBasicMaterial({ color: linCol(PALETTE.line), transparent: true, opacity: 0.55 });
    g.add(new THREE.LineSegments(refGeo, refMat));

    // 2) Live deformed beam tube with switchable solid structural tone vs per-vertex deflection gradient
    const tone = elementTone(cfg.role || "existing");
    const solidMat = new THREE.MeshStandardMaterial({
      color: linCol(tone.body),
      roughness: 0.88,
      metalness: 0.04,
    });
    const gradientMat = new THREE.MeshStandardMaterial({
      color: 0xffffff,
      vertexColors: true,
      roughness: 0.72,
      metalness: 0.06,
    });
    const curve = new THREE.CatmullRomCurve3([new THREE.Vector3(s[0], s[1], s[2]), new THREE.Vector3(e[0], e[1], e[2])]);
    const mesh = new THREE.Mesh(new THREE.TubeGeometry(curve, 48, r, 16, false), STATE.showGradient ? gradientMat : solidMat);
    g.add(mesh);
    g.userData = {
      mesh,
      solidMat,
      gradientMat,
      radius: r,
      start: new THREE.Vector3(s[0], s[1], s[2]),
      end: new THREE.Vector3(e[0], e[1], e[2]),
      deformScale: cfg.deformScale || 15,
      maxDeflectionMm: cfg.maxDeflectionMm || 5.0,
    };
    return g;
  }

  function updateDeformableBeam(g, pts, valsMm, useGradient) {
    if (!g || !pts || pts.length < 2) return;
    const tubularSegs = 48;
    const radialSegs = 16;
    const vecs = pts.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
    const curve = new THREE.CatmullRomCurve3(vecs);
    const geo = new THREE.TubeGeometry(curve, tubularSegs, g.userData.radius, radialSegs, false);

    if (useGradient) {
      const maxMm = Math.max(0.01, g.userData.maxDeflectionMm || 5.0);
      const count = geo.attributes.position.count;
      const colors = new Float32Array(count * 3);
      const rings = tubularSegs + 1;
      const perRing = radialSegs + 1;
      const hasVals = Array.isArray(valsMm) && valsMm.length >= 2;
      const refPt = new THREE.Vector3();

      for (let i = 0; i < rings; i++) {
        const u = i / tubularSegs;
        let mm = 0;
        if (hasVals) {
          const pos = u * (valsMm.length - 1);
          const idx0 = Math.floor(pos);
          const idx1 = Math.min(valsMm.length - 1, idx0 + 1);
          const frac = pos - idx0;
          mm = valsMm[idx0] * (1 - frac) + valsMm[idx1] * frac;
        } else {
          const p = curve.getPoint(u);
          refPt.lerpVectors(g.userData.start, g.userData.end, u);
          mm = (p.distanceTo(refPt) / g.userData.deformScale) * 1000.0;
        }
        const c = sampleDeflColorLinear(mm / maxMm);
        const base = i * perRing;
        for (let j = 0; j < perRing; j++) {
          const v = (base + j) * 3;
          colors[v] = c.r;
          colors[v + 1] = c.g;
          colors[v + 2] = c.b;
        }
      }
      geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      g.userData.mesh.material = g.userData.gradientMat;
    } else {
      g.userData.mesh.material = g.userData.solidMat;
    }

    const oldGeo = g.userData.mesh.geometry;
    g.userData.mesh.geometry = geo;
    if (oldGeo) oldGeo.dispose();
  }

  function loadCadBundle(bundle) {
    const key = bundle.manifest + "|" + bundle.binary;
    if (cadCache[key]) return Promise.resolve(cadCache[key]);
    return Promise.all([
      fetch(bundle.manifest).then((r) => { if (!r.ok) throw new Error("CAD manifest HTTP " + r.status); return r.json(); }),
      fetch(bundle.binary).then((r) => { if (!r.ok) throw new Error("CAD binary HTTP " + r.status); return r.arrayBuffer(); }),
    ]).then(([parts, buf]) => {
      const result = { parts, buf };
      cadCache[key] = result;
      return result;
    });
  }

  function orientRod(group, pt, ax) {
    group.position.set(pt[0], pt[1], pt[2]);
    const dir = new THREE.Vector3(ax[0], ax[1], ax[2]).normalize();
    group.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), dir);
  }

  function buildFloorGrid(center, halfSize) {
    const g = new THREE.Group();
    const z = center[2] || 0;
    const h = Math.max(0.75, Math.ceil(halfSize * 4) / 4);
    const step = 0.25;
    const minor = [];
    const major = [];
    const n = Math.round(h / step);
    for (let k = -n; k <= n; k++) {
      const o = k * step;
      const dst = Math.abs(Math.round(o * 1000)) % 1000 === 0 ? major : minor;
      dst.push(center[0] + o, center[1] - h, z, center[0] + o, center[1] + h, z);
      dst.push(center[0] - h, center[1] + o, z, center[0] + h, center[1] + o, z);
    }
    const addLines = (arr, opacity) => {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.Float32BufferAttribute(arr, 3));
      const mat = new THREE.LineBasicMaterial({
        color: linCol(PALETTE.line),
        transparent: true,
        opacity,
        depthWrite: false,
      });
      g.add(new THREE.LineSegments(geo, mat));
    };
    addLines(minor, 0.28);
    addLines(major, 0.65);

    const planeGeo = new THREE.PlaneGeometry(h * 2, h * 2);
    const planeMat = new THREE.MeshBasicMaterial({
      color: linCol(PALETTE.face1),
      transparent: true,
      opacity: 0.45,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const plane = new THREE.Mesh(planeGeo, planeMat);
    plane.position.set(center[0], center[1], z - 0.001);
    g.add(plane);
    return g;
  }

  function buildCommandedPath(data) {
    const group = new THREE.Group();
    const pts = [];
    for (const tlIdx of data.timeline) {
      const fr = data.uniqueFrames[tlIdx];
      if (fr && fr.pathPoint && fr.pathPoint.length >= 3) {
        pts.push(new THREE.Vector3(fr.pathPoint[0], fr.pathPoint[1], fr.pathPoint[2]));
      } else {
        const m = fr && fr.links && (fr.links.link_5 || fr.links.base_link);
        if (m && m.length >= 15) pts.push(new THREE.Vector3(m[12], m[13], m[14]));
      }
    }
    framePositions = pts;
    if (pts.length < 2) return group;

    const fullArr = new Float32Array(pts.length * 3);
    for (let i = 0; i < pts.length; i++) {
      fullArr[i * 3] = pts[i].x;
      fullArr[i * 3 + 1] = pts[i].y;
      fullArr[i * 3 + 2] = pts[i].z;
    }
    const fullGeo = new THREE.BufferGeometry();
    fullGeo.setAttribute("position", new THREE.BufferAttribute(fullArr, 3));
    const fullMat = new THREE.LineBasicMaterial({
      color: linCol(PALETTE.line),
      transparent: true,
      opacity: 0.55,
    });
    group.add(new THREE.Line(fullGeo, fullMat));

    const activeGeo = new THREE.BufferGeometry();
    activeGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(fullArr), 3));
    activeGeo.setDrawRange(0, 1);
    const activeMat = new THREE.LineBasicMaterial({
      color: linCol(PALETTE.ultramarine),
      transparent: true,
      opacity: 0.95,
    });
    pathActiveLine = new THREE.Line(activeGeo, activeMat);
    group.add(pathActiveLine);
    return group;
  }

  function ensureRenderer() {
    if (renderer) return;
    renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false, powerPreference: "high-performance" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.outputEncoding = THREE.sRGBEncoding;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    renderer.setClearColor(linCol(PALETTE.surface), 1);

    scene = new THREE.Scene();

    const hemi = new THREE.HemisphereLight(linCol(PALETTE.text), linCol(PALETTE.base), 0.72);
    hemi.position.set(0, 0, 6);
    scene.add(hemi);

    const key = new THREE.DirectionalLight(linCol(PALETTE.text), 1.35);
    key.position.set(3.5, -3.5, 4.0);
    scene.add(key);

    const fill = new THREE.DirectionalLight(linCol(PALETTE.jointLine), 0.65);
    fill.position.set(-4.0, 2.0, 1.5);
    scene.add(fill);

    const rim = new THREE.DirectionalLight(linCol(PALETTE.text), 0.85);
    rim.position.set(-1.5, 4.0, 2.0);
    scene.add(rim);

    camera = new THREE.PerspectiveCamera(30, 1, 0.02, 80);
    camera.up.set(0, 0, 1);
  }

  function disposeGroup(group) {
    if (!group) return;
    group.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
        else obj.material.dispose();
      }
    });
  }

  function renderGripperTags(grippers) {
    elClamps.innerHTML = "";
    const list = (grippers && grippers.length) ? grippers : [{ key: "L", label: "L-GRIP" }, { key: "R", label: "R-GRIP" }];
    for (const g of list) {
      const span = document.createElement("span");
      span.className = "clamp-tag";
      span.dataset.clamp = g.key;
      span.textContent = g.label;
      elClamps.appendChild(span);
    }
    clampEls = Array.from(elClamps.querySelectorAll(".clamp-tag"));
  }

  function renderStructuralPills(st, hasProps, hasLiveBeam) {
    elStructPills.innerHTML = "";
    livePills = { disp: null, props: null, reactions: null, ra: null, rb: null, moment: null };
    if (!st) return;
    const specParts = [];
    if (st.section) specParts.push(st.section);
    if (typeof st.deformScale === "number" && st.deformScale > 1) specParts.push("DEFORM ×" + st.deformScale);
    if (specParts.length) {
      const spec = document.createElement("div");
      spec.className = "hud-spec label";
      spec.textContent = specParts.join(" · ");
      elStructPills.appendChild(spec);
    }
    const rail = document.createElement("div");
    rail.className = "hud-rail";
    const railWrap = document.createElement("div");
    railWrap.className = "hud-rail-wrap";
    railWrap.appendChild(rail);
    elStructPills.appendChild(railWrap);
    const addCell = (label, value, cls) => {
      const cell = document.createElement("span");
      cell.className = "hud-cell" + (cls ? " " + cls : "");
      const l = document.createElement("span");
      l.className = "hud-k";
      l.textContent = label;
      const v = document.createElement("span");
      v.className = "hud-v";
      v.textContent = value;
      cell.append(l, v);
      rail.appendChild(cell);
      return v;
    };
    if (typeof st.peakDisplacementMm === "number" && st.peakDisplacementMm > 0) {
      livePills.disp = addCell("DISP", st.peakDisplacementMm.toFixed(2) + " MM");
    }
    if (hasLiveBeam) {
      livePills.ra = addCell("R_A", "— N");
      livePills.rb = addCell("R_B", "— N");
      livePills.moment = addCell("M", "— N·M");
    } else if (typeof st.totalReactionN === "number" && st.totalReactionN > 0) {
      addCell("REACTIONS", st.totalReactionN.toFixed(1) + " N");
      if (typeof st.minRobotClearanceMm === "number") addCell("ROBOT", "+" + st.minRobotClearanceMm.toFixed(1) + " MM");
    }
    if (hasProps) livePills.props = addCell("PROPS", "M · T1 · T2");
    if (typeof st.minElementClearanceMm === "number") {
      const label = (!hasLiveBeam && typeof st.totalReactionN === "number" && st.totalReactionN > 0) ? "CARRY" : "CLEARANCE";
      addCell(label, "+" + st.minElementClearanceMm.toFixed(1) + " MM", "ok");
    }
  }

  function mountScene(data, cadData) {
    ensureRenderer();
    if (sceneRoot) {
      scene.remove(sceneRoot);
      disposeGroup(sceneRoot);
    }

    DATA = data;
    sceneRoot = new THREE.Group();
    linkMeshes = {};
    rodGroups = {};
    elementGroups = {};
    propGroups = {};
    deformableBeamGroups = {};
    dynamicTargetRod = null;
    pathActiveLine = null;
    framePositions = [];

    renderGripperTags(data.grippers);
    renderStructuralPills(
      data.structural,
      Array.isArray(data.props) && data.props.length > 0,
      Array.isArray(data.deformableBeams) && data.deformableBeams.length > 0
    );

    const rp = data.refPlane || { center: [0, 0, 0], halfSize: 1.5 };
    sceneRoot.add(buildFloorGrid(rp.center || [0, 0, 0], rp.halfSize || 1.5));

    // Cylindrical structural elements (bamboo canes / tubular members)
    for (const sr of data.staticRods || []) {
      const g = makeCylElement(sr.length, sr.diameter / 2, sr.role || "host");
      orientRod(g, sr.point, sr.axis);
      sceneRoot.add(g);
      g.userData.home = { pt: sr.point, ax: sr.axis };
      if (sr.name) rodGroups[sr.name] = g;
      if (sr.role && !rodGroups[sr.role]) rodGroups[sr.role] = g;
    }

    // Placement scenes with a carried rod: Ultramarine outline of final pose from frame 0
    const lastFr = data.uniqueFrames[data.timeline[data.timeline.length - 1]];
    const finalPose = lastFr && lastFr.rods && lastFr.rods.carried;
    const carriedRod = (data.staticRods || []).find((sr) => sr.name === "carried");
    if (/place/i.test(lastFr && lastFr.stage) && finalPose && carriedRod) {
      const hl = makeCylElement(carriedRod.length, carriedRod.diameter / 2 + 0.0015, "carried");
      hl.userData.solid.visible = false;
      hl.userData.outline.material.color = linCol(PALETTE.ultramarine);
      hl.userData.outline.visible = true;
      orientRod(hl, finalPose.pt, finalPose.ax);
      sceneRoot.add(hl);
    }

    // Dynamic Ultramarine outline highlight for multi-member truss placement scenes (targetRod per frame)
    if ((data.uniqueFrames || []).some((fr) => fr.targetRod)) {
      const sampleTr = data.uniqueFrames.find((fr) => fr.targetRod).targetRod;
      dynamicTargetRod = makeCylElement(sampleTr.length, sampleTr.diameter / 2 + 0.0015, "carried");
      dynamicTargetRod.userData.solid.visible = false;
      dynamicTargetRod.userData.outline.material.color = linCol(PALETTE.ultramarine);
      dynamicTargetRod.userData.outline.visible = true;
      dynamicTargetRod.visible = false;
      sceneRoot.add(dynamicTargetRod);
    }

    // Box / beam structural elements (e.g. steel columns, lintels, staging racks)
    const M = new THREE.Matrix4();
    for (const se of data.staticElements || []) {
      const g = makeBoxElement(se.size, se.role || "existing", 0);
      M.fromArray(se.matrix);
      g.matrix.copy(M);
      g.matrixWorldNeedsUpdate = true;
      g.userData.homeMatrix = se.matrix.slice();
      sceneRoot.add(g);
      if (se.name) elementGroups[se.name] = g;

      // Outline-only Ultramarine (#3A3CFF) final-position highlight from frame 0, expanded +1.5 mm to avoid z-fighting
      if (se.targetHighlight && se.finalMatrix) {
        const hl = makeBoxElement(se.size, "carried", 0.0015);
        hl.userData.solid.visible = false;
        hl.userData.outline.material.color = linCol(PALETTE.ultramarine);
        hl.userData.outline.visible = true;
        M.fromArray(se.finalMatrix);
        hl.matrix.copy(M);
        hl.matrixWorldNeedsUpdate = true;
        sceneRoot.add(hl);
      }
    }

    // Temporary support props (M, T1, T2)
    const hasProps = Array.isArray(data.props) && data.props.length > 0;
    STATE.showProps = true;
    for (const p of data.props || []) {
      const pg = makePropGroup(p);
      sceneRoot.add(pg);
      propGroups[p.nodeId] = pg;
    }
    if (elProps) {
      elProps.classList.toggle("hidden", !hasProps);
      elProps.classList.toggle("active", STATE.showProps);
      elProps.setAttribute("aria-pressed", String(STATE.showProps));
    }

    // Deformable structural beams (undeformed hairline + live curved tube)
    const hasDefBeams = Array.isArray(data.deformableBeams) && data.deformableBeams.length > 0;
    STATE.showGradient = true;
    let peakLegendMm = 0;
    for (const db of data.deformableBeams || []) {
      const bg = makeDeformableBeam(db);
      sceneRoot.add(bg);
      deformableBeamGroups[db.name] = bg;
      peakLegendMm = Math.max(peakLegendMm, db.maxDeflectionMm || (data.structural && data.structural.peakDisplacementMm) || 5.0);
    }
    if (elGradient) {
      elGradient.classList.toggle("hidden", !hasDefBeams);
      elGradient.classList.toggle("active", STATE.showGradient);
      elGradient.setAttribute("aria-pressed", String(STATE.showGradient));
    }
    if (elGradientLegend) {
      elGradientLegend.classList.toggle("hidden", !(hasDefBeams && STATE.showGradient));
      if (elGradientMax && peakLegendMm > 0) elGradientMax.textContent = peakLegendMm.toFixed(1) + " MM";
    }

    // Articulated binary CAD bundle (e.g. UR10e + Robotiq 2F-85 from ur10e-data/links.bin)
    if (cadData && cadData.parts && cadData.buf) {
      let byteOff = 0;
      for (const part of cadData.parts) {
        const geo = new THREE.BufferGeometry();
        geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(cadData.buf, byteOff, part.vertices * 3), 3));
        byteOff += part.vertices * 12;
        geo.setIndex(new THREE.BufferAttribute(new Uint32Array(cadData.buf, byteOff, part.indices), 1));
        byteOff += part.indices * 4;
        geo.computeVertexNormals();

        const isGrip = part.name.startsWith("robotiq_");
        const isJoint = /shoulder|wrist_2|knuckle/.test(part.name);
        const bodyColor = isGrip
          ? (part.name.includes("finger") ? PALETTE.detail : PALETTE.joint)
          : (isJoint ? PALETTE.joint : PALETTE.edge);

        const baseMat = new THREE.MeshStandardMaterial({
          color: linCol(bodyColor),
          roughness: isGrip ? 0.78 : 0.82,
          metalness: 0.14,
        });
        const lockMat = new THREE.MeshStandardMaterial({
          color: linCol(PALETTE.ultramarine),
          emissive: linCol(PALETTE.ultramarine),
          emissiveIntensity: 0.16,
          roughness: 0.68,
          metalness: 0.10,
        });

        const grp = new THREE.Group();
        grp.matrixAutoUpdate = false;
        const mesh = new THREE.Mesh(geo, baseMat);
        grp.add(mesh);
        sceneRoot.add(grp);

        if (!linkMeshes[part.name]) linkMeshes[part.name] = [];
        linkMeshes[part.name].push({
          group: grp,
          mesh,
          baseMat,
          lockMat,
          edgeLines: null,
          baseEdgeMat: null,
          lockEdgeMat: null,
          jawKey: isGrip ? "gripper" : null,
        });
      }
    }

    const roleTone = {
      chassis_backbone: { body: PALETTE.detail, edge: PALETTE.jointLine, op: 0.42 },
      chassis_plate:    { body: PALETTE.edge,   edge: PALETTE.linkLine,  op: 0.36 },
      sled:             { body: PALETTE.joint,  edge: PALETTE.linkLine,  op: 0.38 },
      jaw_static:       { body: PALETTE.link,   edge: PALETTE.detail,    op: 0.45 },
      jaw_active:       { body: PALETTE.joint,  edge: PALETTE.linkLine,  op: 0.45 },
      jaw_main:         { body: PALETTE.link,   edge: PALETTE.detail,    op: 0.45 },
    };

    for (const m of data.meshes || []) {
      const tone = roleTone[m.role] || roleTone.chassis_plate;
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.Float32BufferAttribute(m.positions, 3));
      geo.setAttribute("normal", new THREE.Float32BufferAttribute(m.normals, 3));

      const baseMat = new THREE.MeshStandardMaterial({
        color: linCol(tone.body),
        roughness: 0.86,
        metalness: 0.08,
        polygonOffset: true,
        polygonOffsetFactor: 1,
        polygonOffsetUnits: 1,
      });

      const lockMat = new THREE.MeshStandardMaterial({
        color: linCol(PALETTE.ultramarine),
        emissive: linCol(PALETTE.ultramarine),
        emissiveIntensity: 0.14,
        roughness: 0.72,
        metalness: 0.06,
        polygonOffset: true,
        polygonOffsetFactor: 1,
        polygonOffsetUnits: 1,
      });

      const grp = new THREE.Group();
      grp.matrixAutoUpdate = false;
      const mesh = new THREE.Mesh(geo, baseMat);
      grp.add(mesh);

      let edgeLines = null, baseEdgeMat = null, lockEdgeMat = null;
      if (m.edges && m.edges.length > 0) {
        const eGeo = new THREE.BufferGeometry();
        eGeo.setAttribute("position", new THREE.Float32BufferAttribute(m.edges, 3));
        baseEdgeMat = new THREE.LineBasicMaterial({
          color: linCol(tone.edge),
          transparent: true,
          opacity: tone.op,
        });
        lockEdgeMat = new THREE.LineBasicMaterial({
          color: linCol(PALETTE.ultramarineText),
          transparent: true,
          opacity: 0.85,
        });
        edgeLines = new THREE.LineSegments(eGeo, baseEdgeMat);
        grp.add(edgeLines);
      }

      sceneRoot.add(grp);
      if (!linkMeshes[m.link]) linkMeshes[m.link] = [];
      linkMeshes[m.link].push({ group: grp, mesh, baseMat, lockMat, edgeLines, baseEdgeMat, lockEdgeMat, jawKey: m.jawKey });
    }

    pathGroup = buildCommandedPath(data);
    pathGroup.visible = STATE.showPath;
    sceneRoot.add(pathGroup);
    scene.add(sceneRoot);

    const camCfg = data.camera || {};
    const tgt = camCfg.target || [0.4, 0, 0.3];
    CAM.target.set(tgt[0], tgt[1], tgt[2]);
    CAM.dist = camCfg.dist || 2.5;
    CAM.el = THREE.MathUtils.clamp(THREE.MathUtils.degToRad(camCfg.elevDeg !== undefined ? camCfg.elevDeg : 22), MIN_EL, MAX_EL);
    CAM.az = THREE.MathUtils.degToRad(camCfg.azDeg !== undefined ? camCfg.azDeg : -135);
    CAM.home = { target: CAM.target.clone(), dist: CAM.dist, el: CAM.el, az: CAM.az };
    CAM.tween = null;

    camera.fov = camCfg.fov || 30;
    STATE.activeView = "iso";
    for (const b of viewBtns) b.classList.toggle("active", b.dataset.view === "iso");
    placeCamera();
    resize();

    const n = data.timeline.length;
    elScrubber.max = String(Math.max(0, n - 1));
    taskSegments = buildTaskSegments(data);
    renderTaskTrack(taskSegments);

    STATE.idx = 0;
    STATE.acc = 0;
    STATE.playing = true;
    applyTimelineIndex(0);
    updatePlayButton();
    elOverlay.classList.add("hidden");
  }

  function placeCamera() {
    if (!camera) return;
    camera.position.set(
      CAM.target.x + CAM.dist * Math.cos(CAM.el) * Math.cos(CAM.az),
      CAM.target.y + CAM.dist * Math.cos(CAM.el) * Math.sin(CAM.az),
      CAM.target.z + CAM.dist * Math.sin(CAM.el)
    );
    camera.lookAt(CAM.target);
  }

  function resize() {
    if (!renderer || !camera) return;
    const rect = canvas.parentElement.getBoundingClientRect();
    const w = Math.max(1, Math.floor(rect.width));
    const h = Math.max(1, Math.floor(rect.height));
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    if (DATA) renderer.render(scene, camera);
  }

  function applyTimelineIndex(ti) {
    if (!DATA) return;
    const n = DATA.timeline.length;
    STATE.idx = Math.max(0, Math.min(n - 1, ti | 0));
    const uid = DATA.timeline[STATE.idx];
    const fr = DATA.uniqueFrames[uid];
    const closed = new Set(fr.closed || []);
    const M = new THREE.Matrix4();

    for (const [ln, items] of Object.entries(linkMeshes)) {
      const arr = fr.links && fr.links[ln];
      if (!arr) continue;
      M.fromArray(arr);
      for (const it of items) {
        it.group.matrix.copy(M);
        it.group.matrixWorldNeedsUpdate = true;
        if (it.jawKey) {
          const locked = closed.has(it.jawKey);
          it.mesh.material = locked ? it.lockMat : it.baseMat;
          if (it.edgeLines) it.edgeLines.material = locked ? it.lockEdgeMat : it.baseEdgeMat;
        }
      }
    }

    if (fr.rods) {
      for (const [name, pose] of Object.entries(fr.rods)) {
        const g = rodGroups[name];
        if (!g || !pose.pt || !pose.ax) continue;
        const missing = pose.pt[2] < PARKED_Z;
        const home = g.userData.home;
        if (missing && home) orientRod(g, home.pt, home.ax);
        else orientRod(g, pose.pt, pose.ax);
        const isCarried = fr.carriedRod ? (name === fr.carriedRod) : CARRIED_ROLES.has(g.userData.defaultRole);
        setCylRole(g, isCarried ? "carried" : "host");
        g.userData.solid.visible = !missing;
        g.userData.outline.visible = missing;
      }
    }

    if (dynamicTargetRod) {
      if (fr.targetRod && fr.targetRod.pt && fr.targetRod.ax) {
        orientRod(dynamicTargetRod, fr.targetRod.pt, fr.targetRod.ax);
        dynamicTargetRod.visible = true;
      } else {
        dynamicTargetRod.visible = false;
      }
    }

    if (fr.elements) {
      for (const [name, st] of Object.entries(fr.elements)) {
        const g = elementGroups[name];
        if (!g) continue;
        const missing = st.state === "missing";
        if (missing && g.userData.homeMatrix) {
          M.fromArray(g.userData.homeMatrix);
        } else if (st.matrix) {
          M.fromArray(st.matrix);
        }
        g.matrix.copy(M);
        g.matrixWorldNeedsUpdate = true;
        g.userData.solid.visible = !missing;
        g.userData.outline.visible = missing;
      }
    }

    if (fr.activeProps && Object.keys(propGroups).length > 0) {
      const act = new Set(fr.activeProps);
      for (const [nid, pg] of Object.entries(propGroups)) {
        pg.visible = STATE.showProps;
        const isOn = act.has(nid);
        pg.userData.active.visible = isOn;
        pg.userData.released.visible = !isOn;
      }
      if (livePills.props) {
        livePills.props.textContent = !STATE.showProps ? "HIDDEN"
          : fr.activeProps.length > 0 ? fr.activeProps.join(" · ") : "RELEASED · BARE FRAME";
      }
    }

    if (fr.deformedBeams) {
      const valsMap = fr.deformedBeamValues || {};
      for (const [name, pts] of Object.entries(fr.deformedBeams)) {
        updateDeformableBeam(deformableBeamGroups[name], pts, valsMap[name], STATE.showGradient);
      }
    }

    if (fr.telemetry) {
      if (livePills.disp && typeof fr.telemetry.displacementMm === "number") {
        livePills.disp.textContent = fr.telemetry.displacementMm.toFixed(2) + " MM";
      }
      if (livePills.ra && typeof fr.telemetry.reactionAN === "number") {
        livePills.ra.textContent = fr.telemetry.reactionAN.toFixed(1) + " N";
        livePills.rb.textContent = fr.telemetry.reactionBN.toFixed(1) + " N";
      }
      if (livePills.moment && typeof fr.telemetry.momentNm === "number") {
        livePills.moment.textContent = fr.telemetry.momentNm.toFixed(2) + " N·M";
      }
    }

    if (pathActiveLine) {
      pathActiveLine.geometry.setDrawRange(0, Math.min(framePositions.length, STATE.idx + 1));
    }

    const pct = n > 1 ? (STATE.idx / (n - 1)) * 100 : 0;
    elScrubber.value = String(STATE.idx);
    elPlayhead.style.left = pct.toFixed(2) + "%";

    let activeSeg = taskSegments[0] || null;
    let activeIdx = 0;
    for (let k = 0; k < taskSegments.length; k++) {
      const seg = taskSegments[k];
      const isActive = STATE.idx >= seg.start && STATE.idx < seg.end;
      const isPast = STATE.idx >= seg.end;
      if (isActive) { activeSeg = seg; activeIdx = k; }
      if (seg.el) seg.el.classList.toggle("active", isActive);
      if (seg.fillEl) {
        const span = Math.max(1, seg.end - seg.start);
        const segPct = isPast ? 100 : isActive ? ((STATE.idx - seg.start + 1) / span) * 100 : 0;
        seg.fillEl.style.width = segPct.toFixed(2) + "%";
      }
    }

    const fps = DATA.fps || 30;
    elFrame.textContent = String(STATE.idx + 1).padStart(3, "0") + " / " + String(n).padStart(3, "0");
    elTime.textContent = fmtTime(STATE.idx, fps) + " / " + fmtTime(n - 1, fps) + " · " + fps + " FPS";

    const taskName = activeSeg ? activeSeg.name : extractTaskName(fr);
    elStage.textContent = taskName;
    let phaseClean = String(fr.phaseLabel || fr.phase || "").replace(/^\[\d+\/\d+\]\s*/, "").trim();
    const tn = String(taskName || "").trim().toLowerCase();
    if (tn && phaseClean.toLowerCase().startsWith(tn)) phaseClean = phaseClean.slice(tn.length).replace(/^[\s·:—-]+/, "");
    if (phaseClean.trim().toLowerCase() === tn) phaseClean = "";
    if (/^\d+\s*\/\s*\d+$/.test(phaseClean.trim())) phaseClean = "";
    elPhase.textContent = phaseClean.toUpperCase();
    elPhase.hidden = !phaseClean;
    elTask.textContent = "TASK " + (activeIdx + 1) + " / " + Math.max(1, taskSegments.length) + " · " + taskName.toUpperCase();

    for (const el of clampEls) {
      const keys = el.dataset.clamp.split(",");
      el.classList.toggle("engaged", keys.some((k) => closed.has(k)));
    }

    renderer.render(scene, camera);
  }

  function updatePlayButton() {
    elPlay.textContent = STATE.playing ? "PAUSE" : "PLAY";
    elPlay.classList.toggle("active", STATE.playing);
  }

  function togglePlay() {
    STATE.playing = !STATE.playing;
    STATE.acc = 0;
    STATE.lastTs = performance.now();
    updatePlayButton();
  }

  function setViewPreset(name) {
    if (!CAM.home) return;
    STATE.activeView = name;
    for (const b of viewBtns) b.classList.toggle("active", b.dataset.view === name);

    let toEl = CAM.home.el;
    let toAz = CAM.home.az;
    let toDist = CAM.home.dist;
    const toTarget = CAM.home.target.clone();

    if (name === "front") {
      toEl = THREE.MathUtils.degToRad(6);
      toAz = THREE.MathUtils.degToRad(-90);
    } else if (name === "top") {
      toEl = MAX_EL;
      toAz = THREE.MathUtils.degToRad(-90);
    }

    const dur = reducedMotion() ? 0 : CAM_DURATION;
    if (dur <= 0) {
      CAM.target.copy(toTarget);
      CAM.dist = toDist;
      CAM.el = toEl;
      CAM.az = toAz;
      CAM.tween = null;
      placeCamera();
      renderer.render(scene, camera);
      return;
    }

    CAM.tween = {
      t0: performance.now(),
      dur,
      from: { target: CAM.target.clone(), dist: CAM.dist, el: CAM.el, az: CAM.az },
      to: { target: toTarget, dist: toDist, el: toEl, az: toAz },
    };
  }

  function easeCam(t) {
    return t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
  }

  function tick(ts) {
    requestAnimationFrame(tick);
    if (!DATA) return;

    let dirty = false;
    if (CAM.tween) {
      const u = Math.min(1, (ts - CAM.tween.t0) / CAM.tween.dur);
      const k = easeCam(u);
      CAM.target.lerpVectors(CAM.tween.from.target, CAM.tween.to.target, k);
      CAM.dist = THREE.MathUtils.lerp(CAM.tween.from.dist, CAM.tween.to.dist, k);
      CAM.el = THREE.MathUtils.lerp(CAM.tween.from.el, CAM.tween.to.el, k);
      CAM.az = THREE.MathUtils.lerp(CAM.tween.from.az, CAM.tween.to.az, k);
      placeCamera();
      dirty = true;
      if (u >= 1) CAM.tween = null;
    }

    if (STATE.playing) {
      const dt = Math.min(0.1, Math.max(0, (ts - (STATE.lastTs || ts)) / 1000));
      STATE.lastTs = ts;
      STATE.acc += dt * (DATA.fps || 30) * STATE.speed;
      if (STATE.acc >= 1) {
        const adv = Math.floor(STATE.acc);
        STATE.acc -= adv;
        applyTimelineIndex((STATE.idx + adv) % DATA.timeline.length);
        dirty = false;
      }
    } else {
      STATE.lastTs = ts;
    }

    if (dirty) renderer.render(scene, camera);
  }

  function closeSceneMenu() {
    if (!elSceneMenu || !elSceneMenuBtn) return;
    elSceneMenu.classList.add("hidden");
    elSceneMenuBtn.setAttribute("aria-expanded", "false");
  }

  function toggleSceneMenu() {
    if (!elSceneMenu || !elSceneMenuBtn) return;
    const willOpen = elSceneMenu.classList.contains("hidden");
    elSceneMenu.classList.toggle("hidden", !willOpen);
    elSceneMenuBtn.setAttribute("aria-expanded", String(willOpen));
  }

  function loadExample(id, pushUrl) {
    if (!EXAMPLES.length) return;
    const ex = EXAMPLES.find((e) => e.id === id) || EXAMPLES[0];
    STATE.exampleId = ex.id;
    for (const b of exampleBtns) {
      const isAct = b.dataset.example === ex.id;
      b.classList.toggle("active", isAct);
      if (b.getAttribute("role") === "option") b.setAttribute("aria-selected", String(isAct));
    }
    if (elSceneMenuLabel) elSceneMenuLabel.textContent = ex.label;
    closeSceneMenu();
    elHeaderTitle.textContent = "Motus.NET";
    elHeaderTitle.title = "Motus.NET";

    if (pushUrl && window.history && window.history.replaceState) {
      const u = new URL(location.href);
      u.searchParams.set("scene", ex.id);
      window.history.replaceState(null, "", u.toString());
    }

    const seq = ++loadSeq;
    elStatus.textContent = "LOADING " + ex.label;
    elOverlay.classList.remove("hidden");

    fetch(ex.file)
      .then((res) => {
        if (!res.ok) throw new Error("HTTP " + res.status);
        return res.json();
      })
      .then((data) => {
        if (seq !== loadSeq) return null;
        if (data.cadBundle) {
          return loadCadBundle(data.cadBundle).then((cad) => ({ data, cad }));
        }
        return { data, cad: null };
      })
      .then((res) => {
        if (!res || seq !== loadSeq) return;
        mountScene(res.data, res.cad);
        if (!started) {
          started = true;
          requestAnimationFrame(tick);
        }
      })
      .catch((err) => {
        if (seq !== loadSeq) return;
        elStatus.textContent = "FAILED TO LOAD SCENE · " + String(err.message || err).toUpperCase();
      });
  }

  function renderExampleBar(manifest) {
    EXAMPLES = manifest;
    elExampleBar.innerHTML = "";
    if (elSceneMenu) elSceneMenu.innerHTML = "";
    for (const ex of EXAMPLES) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "btn hit btn-compact";
      btn.dataset.example = ex.id;
      btn.textContent = ex.label;
      btn.title = ex.subtitle || ex.title;
      btn.addEventListener("click", () => loadExample(ex.id, true));
      elExampleBar.appendChild(btn);

      if (elSceneMenu) {
        const item = document.createElement("button");
        item.type = "button";
        item.className = "scene-menu-item";
        item.setAttribute("role", "option");
        item.setAttribute("aria-selected", "false");
        item.dataset.example = ex.id;
        item.textContent = ex.label;
        item.title = ex.subtitle || ex.title;
        item.addEventListener("click", () => loadExample(ex.id, true));
        elSceneMenu.appendChild(item);
      }
    }
    exampleBtns = Array.from(document.querySelectorAll("#example-bar [data-example], #scene-menu [data-example]"));
  }

  // Pointer orbit / pan / two-finger pinch-zoom & pan / wheel zoom
  const drag = { mode: null, x: 0, y: 0 };
  const pointers = new Map();
  const pinch = { dist: 0, midX: 0, midY: 0 };
  function readTwoPointers() {
    const it = pointers.values();
    const a = it.next().value;
    const b = it.next().value;
    return {
      dist: Math.hypot(b.x - a.x, b.y - a.y),
      midX: (a.x + b.x) * 0.5,
      midY: (a.y + b.y) * 0.5,
    };
  }
  function panCamera(dx, dy) {
    const scale = CAM.dist * 0.0014;
    const right = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld, 0);
    const up = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld, 1);
    CAM.target.addScaledVector(right, -dx * scale);
    CAM.target.addScaledVector(up, dy * scale);
  }
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  // Prevent iOS Safari page-pinch hijack on the 3D canvas
  canvas.addEventListener("gesturestart", (e) => e.preventDefault(), { passive: false });
  canvas.addEventListener("gesturechange", (e) => e.preventDefault(), { passive: false });
  canvas.addEventListener("pointerdown", (e) => {
    try { canvas.setPointerCapture(e.pointerId); } catch (_) {}
    CAM.tween = null;
    pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (pointers.size >= 2) {
      drag.mode = "pinch";
      const g = readTwoPointers();
      pinch.dist = g.dist;
      pinch.midX = g.midX;
      pinch.midY = g.midY;
    } else {
      drag.mode = (e.button === 2 || e.shiftKey) ? "pan" : "orbit";
      drag.x = e.clientX;
      drag.y = e.clientY;
    }
    for (const b of viewBtns) b.classList.remove("active");
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!pointers.has(e.pointerId) || !drag.mode || !DATA) return;
    pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (drag.mode === "pinch" && pointers.size >= 2) {
      const g = readTwoPointers();
      if (pinch.dist > 1 && g.dist > 1) {
        CAM.dist = THREE.MathUtils.clamp(CAM.dist * (pinch.dist / g.dist), MIN_DIST, MAX_DIST);
      }
      panCamera(g.midX - pinch.midX, g.midY - pinch.midY);
      pinch.dist = g.dist;
      pinch.midX = g.midX;
      pinch.midY = g.midY;
    } else if (drag.mode === "orbit") {
      const dx = e.clientX - drag.x;
      const dy = e.clientY - drag.y;
      drag.x = e.clientX;
      drag.y = e.clientY;
      CAM.az -= dx * 0.006;
      CAM.el = THREE.MathUtils.clamp(CAM.el + dy * 0.006, MIN_EL, MAX_EL);
    } else if (drag.mode === "pan") {
      const dx = e.clientX - drag.x;
      const dy = e.clientY - drag.y;
      drag.x = e.clientX;
      drag.y = e.clientY;
      panCamera(dx, dy);
    }
    placeCamera();
    renderer.render(scene, camera);
  });
  function releasePointer(e) {
    pointers.delete(e.pointerId);
    if (pointers.size >= 2) {
      drag.mode = "pinch";
      const g = readTwoPointers();
      pinch.dist = g.dist;
      pinch.midX = g.midX;
      pinch.midY = g.midY;
    } else if (pointers.size === 1) {
      const rem = pointers.values().next().value;
      drag.mode = "orbit";
      drag.x = rem.x;
      drag.y = rem.y;
    } else {
      drag.mode = null;
    }
  }
  canvas.addEventListener("pointerup", releasePointer);
  canvas.addEventListener("pointercancel", releasePointer);
  canvas.addEventListener("wheel", (e) => {
    if (!DATA) return;
    e.preventDefault();
    CAM.tween = null;
    const factor = Math.exp(e.deltaY * 0.001);
    CAM.dist = THREE.MathUtils.clamp(CAM.dist * factor, MIN_DIST, MAX_DIST);
    placeCamera();
    renderer.render(scene, camera);
  }, { passive: false });

  elPlay.addEventListener("click", togglePlay);
  elPrev.addEventListener("click", () => {
    if (!DATA) return;
    STATE.playing = false;
    updatePlayButton();
    applyTimelineIndex((STATE.idx - 1 + DATA.timeline.length) % DATA.timeline.length);
  });
  elNext.addEventListener("click", () => {
    if (!DATA) return;
    STATE.playing = false;
    updatePlayButton();
    applyTimelineIndex((STATE.idx + 1) % DATA.timeline.length);
  });
  elScrubber.addEventListener("input", () => {
    if (!DATA) return;
    STATE.playing = false;
    updatePlayButton();
    applyTimelineIndex(parseInt(elScrubber.value, 10) || 0);
  });

  if (elScrubberBox) {
    let scrubbing = false;
    const scrubToClientX = (clientX) => {
      if (!DATA || !DATA.timeline || !DATA.timeline.length) return;
      const rect = elScrubberBox.getBoundingClientRect();
      if (rect.width <= 0) return;
      const ratio = Math.max(0, Math.min(1, (clientX - rect.left) / rect.width));
      const idx = Math.round(ratio * (DATA.timeline.length - 1));
      STATE.playing = false;
      updatePlayButton();
      applyTimelineIndex(idx);
    };

    elScrubberBox.addEventListener("pointerdown", (e) => {
      if (!DATA) return;
      e.preventDefault();
      scrubbing = true;
      if (elScrubberBox.setPointerCapture) {
        try { elScrubberBox.setPointerCapture(e.pointerId); } catch (_) {}
      }
      scrubToClientX(e.clientX);
    });
    elScrubberBox.addEventListener("pointermove", (e) => {
      if (!scrubbing) return;
      e.preventDefault();
      scrubToClientX(e.clientX);
    });
    elScrubberBox.addEventListener("pointerup", () => { scrubbing = false; });
    elScrubberBox.addEventListener("pointercancel", () => { scrubbing = false; });

    // Touch fallback for browsers where native range input intercepts touch gestures
    elScrubberBox.addEventListener("touchstart", (e) => {
      if (!DATA || !e.touches || !e.touches.length) return;
      e.preventDefault();
      scrubbing = true;
      scrubToClientX(e.touches[0].clientX);
    }, { passive: false });
    elScrubberBox.addEventListener("touchmove", (e) => {
      if (!scrubbing || !e.touches || !e.touches.length) return;
      e.preventDefault();
      scrubToClientX(e.touches[0].clientX);
    }, { passive: false });
    elScrubberBox.addEventListener("touchend", () => { scrubbing = false; });
    elScrubberBox.addEventListener("touchcancel", () => { scrubbing = false; });
  }

  if (elSceneMenuBtn) {
    elSceneMenuBtn.addEventListener("click", (e) => {
      e.stopPropagation();
      toggleSceneMenu();
    });
  }
  document.addEventListener("pointerdown", (e) => {
    if (elSceneMenuWrap && !elSceneMenuWrap.contains(e.target)) closeSceneMenu();
  });
  elPath.addEventListener("click", () => {
    STATE.showPath = !STATE.showPath;
    elPath.classList.toggle("active", STATE.showPath);
    elPath.setAttribute("aria-pressed", String(STATE.showPath));
    if (pathGroup) {
      pathGroup.visible = STATE.showPath;
      renderer.render(scene, camera);
    }
  });
  elPath.classList.toggle("active", STATE.showPath);

  if (elGradient) {
    elGradient.addEventListener("click", () => {
      STATE.showGradient = !STATE.showGradient;
      elGradient.classList.toggle("active", STATE.showGradient);
      elGradient.setAttribute("aria-pressed", String(STATE.showGradient));
      if (elGradientLegend) {
        const hasDef = Object.keys(deformableBeamGroups).length > 0;
        elGradientLegend.classList.toggle("hidden", !(hasDef && STATE.showGradient));
      }
      if (DATA) applyTimelineIndex(STATE.idx);
    });
  }

  if (elProps) {
    elProps.addEventListener("click", () => {
      STATE.showProps = !STATE.showProps;
      elProps.classList.toggle("active", STATE.showProps);
      elProps.setAttribute("aria-pressed", String(STATE.showProps));
      if (DATA) applyTimelineIndex(STATE.idx);
    });
  }

  for (const b of viewBtns) b.addEventListener("click", () => setViewPreset(b.dataset.view));
  for (const b of speedBtns) {
    b.addEventListener("click", () => {
      STATE.speed = parseFloat(b.dataset.speed) || 1;
      for (const s of speedBtns) s.classList.toggle("active", s === b);
    });
  }

  window.addEventListener("keydown", (e) => {
    if (!DATA) return;
    if (e.target && (e.target.tagName === "INPUT" || e.target.tagName === "TEXTAREA")) return;
    if (e.code === "Escape") {
      closeSceneMenu();
      return;
    }
    if (e.code === "Space") {
      e.preventDefault();
      togglePlay();
    } else if (e.code === "ArrowRight") {
      e.preventDefault();
      STATE.playing = false;
      updatePlayButton();
      applyTimelineIndex((STATE.idx + 1) % DATA.timeline.length);
    } else if (e.code === "ArrowLeft") {
      e.preventDefault();
      STATE.playing = false;
      updatePlayButton();
      applyTimelineIndex((STATE.idx - 1 + DATA.timeline.length) % DATA.timeline.length);
    } else if (e.key === "r" || e.key === "R") {
      setViewPreset("iso");
    }
  });

  window.addEventListener("resize", resize);
  if (typeof ResizeObserver !== "undefined" && canvas && canvas.parentElement) {
    new ResizeObserver(() => resize()).observe(canvas.parentElement);
  }

  // Boot: fetch preplanned/manifest.json and load ?scene=<id> (or first manifest entry)
  fetch("preplanned/manifest.json")
    .then((res) => {
      if (!res.ok) throw new Error("HTTP " + res.status);
      return res.json();
    })
    .then((manifest) => {
      if (!Array.isArray(manifest) || manifest.length === 0) throw new Error("Empty manifest");
      renderExampleBar(manifest);
      const requested = qParams.get("scene");
      loadExample(requested || manifest[0].id, false);
    })
    .catch((err) => {
      elStatus.textContent = "FAILED TO LOAD MANIFEST · " + String(err.message || err).toUpperCase();
    });
})();
