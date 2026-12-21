/**
 * Motus.Viewer Three.js draw layer for the ICD/LIS bamboo arm.
 * Visual/UX ported from the retired standalone HTML preview (bamboo-viewer/next.html).
 * Joint angles, grips, the strut pose, task frames, and collision tint names come from C#;
 * this file does not decide kinematics or collision.
 *
 * Geometry: every arm box, the pole, strut and ground are built from the cell description C#
 * hands to initThreeJs (read from bamboo_icd.urdf + BambooIcdCell) — the exact shapes Motus.NET
 * collides. Frame: native Three.js Y-up; Motus.NET world is Z-up (Motus = Rx(+90°)·viewer).
 */
(function () {
  'use strict';

  var DEG = Math.PI / 180;

  var POLE_Y = 0.40;
  var groundMesh = null;
  var PICK = { x: 0, y: 0.00778, z: 0.09194 };
  var PLACE = { x: 0, y: 0.1506, z: 0.2000 };

  var scene, camera, renderer, view;
  var look, theta, phi, dist;
  var j1, j2, j3, j4, j5, jaw, mount;
  var anchorGroup = null, anchorMarkers = [];
  var lNeg, lPos, rNeg, rPos, strut;
  var gripPigments, gripOpen, gripClosed;
  var strutPool = [];
  var footprintRoot = null;
  var axisGroups = [];
  var frameRoot;
  var colliderByName = {};
  var ready = false;
  var strutGeoTemplate = null;
  var strutNodeOffsets = [-0.09, 0, 0.09];

  // Three r128 writes directly to the display. Read the same sRGB tokens as the UI.
  var style = getComputedStyle(document.documentElement);
  function ink(name) {
    var value = style.getPropertyValue('--andura-color-' + name).trim();
    if (!value) throw new Error('Missing ANDURA colour: ' + name);
    return value;
  }
  function gripColour(state) {
    return new THREE.Color(style.getPropertyValue('--motus-grip-' + state).trim());
  }
  function face(role) {
    return new THREE.MeshLambertMaterial({ color: ink('3d-' + role) });
  }
  function contour(mesh, role) {
    var lines = new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry),
      new THREE.LineBasicMaterial({ color: ink('3d-' + role) }));
    mesh.add(lines);
  }
  var mats = {
    pole: face('edge'),
    strut: new THREE.MeshLambertMaterial({ color: style.getPropertyValue('--motus-workpiece').trim() }),
    node: face('edge')
  };

  function makeLabel(text, css) {
    var c = document.createElement('canvas');
    c.width = 256; c.height = 128;
    var g = c.getContext('2d');
    g.clearRect(0, 0, 256, 128);
    g.font = '500 64px "IBM Plex Mono", monospace';
    g.fillStyle = css;
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText(text, 128, 68);
    var tex = new THREE.CanvasTexture(c);
    var spr = new THREE.Sprite(new THREE.SpriteMaterial({
      map: tex, transparent: true, depthTest: false, depthWrite: false
    }));
    spr.scale.set(0.072, 0.036, 1);
    spr.renderOrder = 2;
    return spr;
  }

  function axisX(color, css, text) {
    var g = new THREE.Group();
    var mat = new THREE.MeshBasicMaterial({ color: color });
    var shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0022, 0.0022, 0.062, 10), mat);
    shaft.rotation.z = -Math.PI / 2;
    g.add(shaft);
    var cone = new THREE.Mesh(new THREE.ConeGeometry(0.0055, 0.014, 10), mat);
    cone.rotation.z = -Math.PI / 2;
    cone.position.x = 0.036;
    g.add(cone);
    var lab = makeLabel(text, css);
    lab.position.set(0.018, 0.026, 0);
    g.add(lab);
    return g;
  }

  function axisY(color, css, text) {
    var g = new THREE.Group();
    var mat = new THREE.MeshBasicMaterial({ color: color });
    var shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0022, 0.0022, 0.062, 10), mat);
    g.add(shaft);
    var cone = new THREE.Mesh(new THREE.ConeGeometry(0.0055, 0.014, 10), mat);
    cone.position.y = 0.036;
    g.add(cone);
    var lab = makeLabel(text, css);
    lab.position.set(0.032, 0.016, 0);
    g.add(lab);
    return g;
  }

  function track(obj) { axisGroups.push(obj); return obj; }

  function registerCollider(name, meshes) {
    colliderByName[name] = meshes;
  }

  // Same formula as BambooIcdCell.PlateShift (C#): plate centre at ±(opening/2 + 2 mm).
  /** pose = [x, y, z, qx, qy, qz, qw] in viewer world, computed by Motus FK in C#. */
  function setStrutPose(pose) {
    if (!pose || pose.length < 7) return;
    strut.position.set(pose[0], pose[1], pose[2]);
    strut.quaternion.set(pose[3], pose[4], pose[5], pose[6]);
  }

  // Studio finish for the URDF boxes. Only shading normals roll over at
  // the edges. Silhouettes, depth and the collision meshes remain exact.
  function partMaterial(part) {
    var role = /^[LR]-grip (jaw|rail)/.test(part.name) ? 'contact' :
      /^[LR]-grip /.test(part.name) ? 'tool' :
      /^θ/.test(part.name) ? 'joint' : 'body';
    var colour = style.getPropertyValue('--motus-robot-' + role).trim();
    return new THREE.ShaderMaterial({
      uniforms: {
        pigment: { value: role === 'tool' ? gripOpen.clone() : new THREE.Color(colour) },
        halfSize: { value: new THREE.Vector3().fromArray(part.size).multiplyScalar(0.5) }
      },
      vertexShader: `
        varying vec3 localPosition;
        void main() {
          localPosition = position;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }`,
      fragmentShader: `
        uniform vec3 pigment, halfSize;
        uniform mat3 normalMatrix;
        varying vec3 localPosition;
        void main() {
          vec3 innerSize = halfSize - min(vec3(0.0055), halfSize * 0.7);
          vec3 offset = localPosition - clamp(localPosition, -innerSize, innerSize);
          vec3 n = normalize(normalMatrix * offset);
          // Neutral key, fill and soft rim, in camera space.
          float key = max(0.0, dot(n, normalize(vec3(-0.45, 0.84, 0.58))));
          float fill = max(0.0, dot(n, normalize(vec3(0.85, 0.2, 0.42))));
          float rim = pow(1.0 - abs(n.z), 3.0);
          float light = 0.46 + key * 0.54 + fill * 0.20;
          vec3 matte = pigment * light + vec3(0.12 * rim + 0.07 * key * key);
          // Fine object-space grain stays attached to each moving part.
          vec3 grain = fract(floor(localPosition * 1700.0) * vec3(0.1031, 0.1030, 0.0973));
          grain += dot(grain, grain.yxz + 33.33);
          float speckle = fract((grain.x + grain.y) * grain.z) - 0.5;
          gl_FragColor = vec4(matte + 0.035 * speckle, 1.0);
        }`
    });
  }

  var minFrameAspect = 1;
  function frameCamera(aspect) {
    // Match the former 34 degree lens at the target. Preserve width on narrow screens.
    var half = dist * Math.tan(17 * DEG);
    var width = half * Math.max(minFrameAspect, aspect);
    // The rack sits left of the truss centre in the home view. Fade the
    // extra margin out as the viewport widens, leaving desktop unchanged.
    var offset = minFrameAspect > 1 ? width * Math.min(0.13, Math.max(0, 1.5 - aspect)) : 0;
    camera.right = width - offset;
    camera.left = -width - offset;
    camera.top = width / aspect;
    camera.bottom = -camera.top;
    camera.updateProjectionMatrix();
  }

  function updateCamera() {
    frameCamera(view.clientWidth / (view.clientHeight || 1) || 1);
    // Keep clipping planes outside the work cell even at maximum zoom.
    var eye = 4;
    camera.position.set(
      look.x + eye * Math.sin(phi) * Math.sin(theta),
      look.y + eye * Math.cos(phi),
      look.z + eye * Math.sin(phi) * Math.cos(theta)
    );
    camera.lookAt(look);
  }

  // Orbit-camera hook (screenshots / docs): spherical angles in degrees around a look-at point.
  window.setBambooCamera = function (thetaDeg, phiDeg, d, lx, ly, lz) {
    theta = thetaDeg * Math.PI / 180; phi = phiDeg * Math.PI / 180; dist = d;
    if (typeof lx === 'number') look.set(lx, ly, lz);
    updateCamera();
    return [theta, phi, dist];
  };

  function resize() {
    if (!view || !renderer) return;
    var w = view.clientWidth, h = view.clientHeight;
    if (w < 1 || h < 1) return;
    frameCamera(w / h);
    renderer.setSize(w, h);
  }

  function makePlaneLabel(text) {
    var c = document.createElement('canvas');
    c.width = 512; c.height = 128;
    var g = c.getContext('2d');
    g.clearRect(0, 0, 512, 128);
    g.font = '500 54px "IBM Plex Mono", monospace';
    g.fillStyle = ink('text'); // ANDURA color.text
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    var tw = g.measureText(text).width;
    var sc = Math.min(1, 480 / Math.max(tw, 1));
    g.save();
    g.translate(256, 64);
    g.scale(sc, 1);
    g.fillText(text, 0, 0);
    g.restore();
    var tex = new THREE.CanvasTexture(c);
    var spr = new THREE.Sprite(new THREE.SpriteMaterial({
      map: tex, transparent: true, depthTest: false, depthWrite: false
    }));
    spr.scale.set(0.11, 0.028, 1);
    spr.renderOrder = 3;
    return spr;
  }

  var HIT_COLOR = new THREE.Color(ink('emergency')).getHex(); // ANDURA color.emergency (Motus hit = P1)
  function clearTints() {
    Object.keys(colliderByName).forEach(function (name) {
      var meshes = colliderByName[name];
      for (var m = 0; m < meshes.length; m++) {
        if (meshes[m].userData.baseMat) meshes[m].material = meshes[m].userData.baseMat;
      }
    });
  }

  function showHits(names) {
    clearTints();
    if (!names || !names.length) return;
    var seen = {};
    for (var i = 0; i < names.length; i++) {
      var name = names[i];
      if (seen[name] || !colliderByName[name]) continue;
      seen[name] = true;
      var meshes = colliderByName[name];
      for (var m = 0; m < meshes.length; m++) {
        var mesh = meshes[m];
        if (!mesh.userData.baseMat) mesh.userData.baseMat = mesh.material;
        if (!mesh.userData.hitMat) {
          mesh.userData.hitMat = new THREE.MeshBasicMaterial({ color: HIT_COLOR });
        }
        mesh.material = mesh.userData.hitMat;
      }
    }
  }

  function makeStrutMesh() {
    var mesh = new THREE.Mesh(strutGeoTemplate, mats.strut.clone());
    mesh.name = 'workpiece';
    var sr = 0.007;
    strutNodeOffsets.forEach(function (z) {
      var n = new THREE.Mesh(new THREE.TorusGeometry(sr + 0.0005, 0.0012, 6, 16), mats.node);
      n.position.z = z;
      mesh.add(n);
    });
    return mesh;
  }

  function drawFootprint(fp) {
    while (footprintRoot.children.length) footprintRoot.remove(footprintRoot.children[0]);
    var edgeMat = new THREE.LineBasicMaterial({ color: ink('3d-link-line') });
    (fp.edges || []).forEach(function (e) {
      var ay = (e.ay != null) ? e.ay : 0.002;
      var by = (e.by != null) ? e.by : 0.002;
      var geo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(e.ax, ay, e.az),
        new THREE.Vector3(e.bx, by, e.bz)
      ]);
      footprintRoot.add(new THREE.Line(geo, edgeMat));
    });
    (fp.nodes || []).forEach(function (n) {
      var ny = (n.y != null) ? n.y : 0.006;
      var dot = new THREE.Mesh(
        new THREE.SphereGeometry(0.006, 12, 10),
        new THREE.MeshBasicMaterial({ color: ink('3d-joint-line') })
      );
      dot.position.set(n.x, ny, n.z);
      footprintRoot.add(dot);
      var lab = makePlaneLabel(String(n.name));
      lab.position.set(n.x, ny + 0.022, n.z);
      footprintRoot.add(lab);
    });
  }

  window.initThreeJs = async function (cellJson) {
    if (typeof THREE === 'undefined') {
      throw new Error('Three.js is not loaded (check lib/three/three.min.js).');
    }
    if (ready) return;
    // 3D labels rasterise once; wait for Plex so their texture never bakes in the browser fallback.
    await document.fonts.load('500 1em "IBM Plex Mono"');
    var cell = typeof cellJson === 'string' ? JSON.parse(cellJson) : cellJson;
    if (!cell || !cell.parts) throw new Error('initThreeJs needs the Motus cell description.');

    POLE_Y = cell.poleY || POLE_Y;

    view = document.getElementById('viewport');
    if (!view) throw new Error('#viewport element not found.');

    renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setClearColor(ink('void'), 1);
    view.appendChild(renderer.domElement);

    scene = new THREE.Scene();
    camera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.01, 30);
    look = new THREE.Vector3(0, 0.20, 0.09);
    theta = 30 * DEG; phi = 60 * DEG; dist = 1.12;
    updateCamera();

    scene.add(new THREE.AmbientLight(ink('text'), 0.86));
    var key = new THREE.DirectionalLight(ink('text'), 0.85);
    key.position.set(-0.6, 1.2, 0.7);
    scene.add(key);

    if (cell.ground.pads && cell.ground.pads.length) {
      var padGroup = [];
      cell.ground.pads.forEach(function (pad, i) {
        var hx = pad.halfX || pad.half, hz = pad.halfZ || pad.half;
        var g = new THREE.Mesh(
          new THREE.PlaneGeometry(hx * 2, hz * 2),
          face('face-2')
        );
        g.rotation.x = -Math.PI / 2;
        g.position.set(pad.x, 0, pad.z);
        scene.add(g);
        padGroup.push(g);
        if (pad.name) registerCollider(pad.name, [g]);
      });
      registerCollider('ground', padGroup);
      groundMesh = padGroup[0];
    } else {
      var ground = new THREE.Mesh(
        new THREE.PlaneGeometry(cell.ground.size, cell.ground.size),
        new THREE.MeshBasicMaterial({ color: ink('void') })
      );
      ground.rotation.x = -Math.PI / 2;
      scene.add(ground);
      registerCollider('ground', [ground]);
      groundMesh = ground;
    }

    // Clip each 100 mm subdivision to its pad. Never draw a floor over the void.
    var vertices = [];
    function floorGrid(x, z, hx, hz) {
      var step = 0.1;
      for (var i = Math.ceil((x - hx) / step); i * step <= x + hx; i++)
        vertices.push(i * step, 0.0006, z - hz, i * step, 0.0006, z + hz);
      for (var j = Math.ceil((z - hz) / step); j * step <= z + hz; j++)
        vertices.push(x - hx, 0.0006, j * step, x + hx, 0.0006, j * step);
    }
    if (cell.ground.pads && cell.ground.pads.length) {
      cell.ground.pads.forEach(function (pad) {
        floorGrid(pad.x, pad.z, pad.halfX || pad.half, pad.halfZ || pad.half);
      });
    } else {
      floorGrid(0, 0, cell.ground.size / 2, cell.ground.size / 2);
    }
    var grid = new THREE.BufferGeometry();
    grid.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
    scene.add(new THREE.LineSegments(grid, new THREE.LineBasicMaterial({
      color: ink('line'), opacity: cell.ground.pads && cell.ground.pads.length ? 0.22 : 0, transparent: true, depthWrite: false
    })));

    var ring = new THREE.Mesh(
      new THREE.RingGeometry(0.020, 0.025, 64),
      new THREE.MeshBasicMaterial({ color: ink('3d-detail'), side: THREE.DoubleSide })
    );
    ring.rotation.x = -Math.PI / 2;
    ring.position.set(PLACE.x, 0.0016, PLACE.z);
    // /bamboo place marker only; /bamboo-truss (fixtures present) marks the clamped base instead.
    if (!(cell.posts && cell.posts.length)) scene.add(ring);

    // /bamboo-truss sets includePole=false: no horizontal hang rod; arm starts at the L-grip dock only.
    if (cell.includePole !== false && cell.pole) {
      var pole = new THREE.Mesh(new THREE.CylinderGeometry(cell.pole.radius, cell.pole.radius, cell.pole.length, cell.pole.segments), mats.pole);
      pole.rotation.z = Math.PI / 2;
      pole.position.set(0, POLE_Y, 0);
      scene.add(pole);
      registerCollider('pole', [pole]);
      [-0.22, 0.16, 0.26].forEach(function (x) {
        var n = new THREE.Mesh(new THREE.TorusGeometry(0.0126, 0.0013, 6, 18), mats.node);
        n.rotation.y = Math.PI / 2;
        n.position.set(x, POLE_Y, 0);
        scene.add(n);
      });
    }

    // /bamboo-truss fixtures: anchor posts, stakes (L-grip anchors) and the feed pegs — exactly the Motus objects.
    if ((cell.posts || []).length) {
      // Keep the outboard feed rack inside the portrait crop.
      minFrameAspect = 1.30;
      // Frame the whole site: the outboard stakes / stock beyond A as well as the A–D span.
      var minX = Math.min.apply(null, cell.posts.map(function (p) { return p.x; }));
      var maxX = Math.max.apply(null, cell.posts.map(function (p) { return p.x; }));
      look.set((minX + maxX) / 2 - 0.12, 0.12, 0.0);
      dist = Math.max(1.12, (maxX - minX) * 1.5);
      updateCamera();
    }
    (cell.posts || []).forEach(function (post) {
      var m = new THREE.Mesh(new THREE.CylinderGeometry(post.radius, post.radius, post.top, 20), mats.node);
      m.position.set(post.x, post.top / 2, post.z);
      scene.add(m);
      registerCollider(post.name, [m]);
    });
    (cell.racks || []).forEach(function (r) {
      var m = new THREE.Mesh(new THREE.BoxGeometry(r.halfX * 2, r.top, r.halfZ * 2), mats.node);
      m.position.set(r.x, r.top / 2, r.z);
      scene.add(m);
      registerCollider(r.name, [m]);
    });
    // /bamboo-truss pit (walls + floor) and node connectors (hubs) — exactly the Motus boxes.
    (cell.pit || []).forEach(function (b) {
      var m = new THREE.Mesh(new THREE.BoxGeometry(b.halfX * 2, b.halfY * 2, b.halfZ * 2),
        face('face-1'));
      contour(m, 'joint');
      m.position.set(b.x, b.y, b.z);
      scene.add(m);
      registerCollider(b.name, [m]);
    });
    hubMeshes = {};
    (cell.hubs || []).forEach(function (h) {
      var m = new THREE.Mesh(new THREE.BoxGeometry(h.half * 2, h.half * 2, h.half * 2),
        face('detail'));
      contour(m, 'joint-line');
      m.position.set(h.x, h.y, h.z);
      m.visible = !!h.fixed;
      scene.add(m);
      registerCollider('hub-' + h.node, [m]);
      hubMeshes[h.node] = { mesh: m, fixed: !!h.fixed };
    });
    // Clamp markers: one ring around each clamped gripper's slot axis + a label naming what it is clamped on
    // (pool of two: the base and, when it is also clamped, the other gripper).
    anchorGroup = new THREE.Group();
    scene.add(anchorGroup);
    anchorMarkers = [];
    for (var ai = 0; ai < 2; ai++) {
      var ring = new THREE.Mesh(new THREE.TorusGeometry(0.034, 0.0035, 10, 48),
        new THREE.MeshBasicMaterial({ color: ink('text'), depthTest: false, transparent: true, opacity: 0.9 }));
      ring.renderOrder = 4;
      ring.visible = false;
      anchorGroup.add(ring);
      anchorMarkers.push({ ring: ring, label: null, text: '' });
    }

    mount = new THREE.Group();


    scene.add(mount);
    mount.add(track(axisX(ink('3d-link-line'), ink('text'), 'L-grip')));

    j1 = new THREE.Group(); scene.add(j1);
    j1.add(track(axisY(ink('3d-link-line'), ink('text'), 'θ1')));
    j2 = new THREE.Group(); scene.add(j2);
    j2.add(track(axisX(ink('3d-link-line'), ink('text'), 'θ2')));
    j3 = new THREE.Group(); scene.add(j3);
    j3.add(track(axisX(ink('3d-link-line'), ink('text'), 'θ3')));
    j4 = new THREE.Group(); scene.add(j4);
    j4.add(track(axisX(ink('3d-link-line'), ink('text'), 'θ4')));
    j5 = new THREE.Group(); scene.add(j5);
    j5.add(track(axisY(ink('3d-link-line'), ink('text'), 'θ5')));
    jaw = new THREE.Group(); scene.add(jaw);
    jaw.add(track(axisX(ink('3d-link-line'), ink('text'), 'R-grip')));

    // Arm boxes straight from the URDF <collision> entries Motus.NET checks (link frame == group frame).
    var linkGroup = { mount: mount, link_1: j1, link_2: j2, link_3: j3, link_4: j4, link_5: j5 };
    var byName = {};
    gripOpen = gripColour('open');
    gripClosed = gripColour('closed');
    gripPigments = [[], []];
    cell.parts.forEach(function (p) {
      var parent = linkGroup[p.link];
      if (!parent) return;
      var mesh = new THREE.Mesh(new THREE.BoxGeometry(p.size[0], p.size[1], p.size[2]), partMaterial(p));
      mesh.name = p.name;
      mesh.position.set(p.pos[0], p.pos[1], p.pos[2]);
      parent.add(mesh);
      registerCollider(p.name, [mesh]);
      byName[p.name] = mesh;
      if (/^[LR]-grip /.test(p.name)) {
        var pigment = mesh.material.uniforms.pigment.value;
        gripPigments[p.name[0] === 'L' ? 0 : 1].push({ value: pigment, open: pigment.clone() });
      }
    });
    lNeg = byName['L-grip jaw-']; lPos = byName['L-grip jaw+'];
    rNeg = byName['R-grip jaw-']; rPos = byName['R-grip jaw+'];

    var sr = cell.strut.radius, sl = cell.strut.length;
    // Node rings at ±0.3·length (±0.09 m on the 0.30 m ICD strut) so shorter canes keep them on the cane.
    strutNodeOffsets = [-0.3 * sl, 0, 0.3 * sl];
    strutGeoTemplate = new THREE.CylinderGeometry(sr, sr, sl, cell.strut.segments);
    strutGeoTemplate.rotateX(Math.PI / 2);
    strut = makeStrutMesh();
    strut.position.set(PICK.x, PICK.y, PICK.z);
    scene.add(strut);
    registerCollider('strut', [strut]);
    strutPool = [strut];

    footprintRoot = new THREE.Group();
    scene.add(footprintRoot);
    if (cell.footprint && cell.footprint.edges) {
      drawFootprint(cell.footprint);
    }
    if (cell.store && cell.store.slots) {
      cell.store.slots.forEach(function (slot, idx) {
        if (idx === 0) return; // primary strut mesh covers first / active
        var mesh = makeStrutMesh();
        mesh.position.set(slot.x, slot.y, slot.z);
        mesh.rotation.order = 'YXZ';
        mesh.rotation.y = (slot.yaw || 0) * DEG;
        mesh.rotation.x = (slot.pitch || 0) * DEG;
        scene.add(mesh);
        strutPool.push(mesh);
        registerCollider('store-' + (slot.id || idx), [mesh]);
      });
    }

    frameRoot = new THREE.Group();
    scene.add(frameRoot);





    view.style.touchAction = 'none';
    var pointers = new Map();
    function separation() {
      var pair = Array.from(pointers.values());
      return Math.max(1, Math.hypot(pair[0].x - pair[1].x, pair[0].y - pair[1].y));
    }
    var pointerDownAt = null;
    view.addEventListener('pointerdown', function (e) {
      if (e.button !== 0 || pointers.size >= 2) return;
      view.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      pointerDownAt = pointers.size === 1 ? { id: e.pointerId, x: e.clientX, y: e.clientY } : null;
      view.classList.add('drag');
    });
    function release(e) {
      var wasClick = e.type === 'pointerup' && pointerDownAt && pointerDownAt.id === e.pointerId &&
        Math.hypot(e.clientX - pointerDownAt.x, e.clientY - pointerDownAt.y) < 5;
      if (pointerDownAt && pointerDownAt.id === e.pointerId) pointerDownAt = null;
      pointers.delete(e.pointerId);
      if (!pointers.size) view.classList.remove('drag');
      if (wasClick) tryPickSupport(e);
    }
    view.addEventListener('pointerup', release);
    view.addEventListener('pointercancel', release);
    view.addEventListener('lostpointercapture', release);
    view.addEventListener('pointermove', function (e) {
      var previous = pointers.get(e.pointerId);
      if (!previous) return;
      var span = pointers.size === 2 ? separation() : 0;
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (span) {
        dist = Math.max(0.35, Math.min(2.4, dist * span / separation()));
      } else {
        theta -= (e.clientX - previous.x) * 0.005;
        phi = Math.max(0.25, Math.min(1.45, phi - (e.clientY - previous.y) * 0.005));
      }
      updateCamera();
    });
    view.addEventListener('wheel', function (e) {
      e.preventDefault();
      dist = Math.max(0.35, Math.min(2.4, dist * (1 + Math.sign(e.deltaY) * 0.06)));
      updateCamera();
    }, { passive: false });

    var home = { theta: theta, phi: phi, dist: dist, look: look.clone() };
    function resetView() {
      theta = home.theta; phi = home.phi; dist = home.dist;
      look.copy(home.look);
      updateCamera();
    }
    view.addEventListener('dblclick', resetView);
    view.tabIndex = 0;
    view.title = 'Orthographic · Drag to orbit · Pinch or scroll to zoom · Double-click or Home to reset';
    view.setAttribute('aria-label', view.title);
    view.addEventListener('keydown', function (e) {
      if (e.key === 'Home') { e.preventDefault(); resetView(); }
    });
    const observer = new ResizeObserver(resize);
    observer.observe(view);
    window.addEventListener('resize', resize);
    resize();

    let animation;
    var lastDraw = -Infinity;
    function loop(now) {
      if (!ready || !view) return;
      animation = requestAnimationFrame(loop);
      // The robot is stationary while a requested structural sample awaits the scan.
      if (view.dataset.seeking === 'true' && now - lastDraw < 200) return;
      lastDraw = now;
      renderer.render(scene, camera);
    }
    animation = requestAnimationFrame(loop);
    ready = true;
    window.disposeBamboo = function () {
      if (!ready) return;
      ready = false;
      cancelAnimationFrame(animation);
      observer.disconnect();
      window.removeEventListener('resize', resize);
      scene.traverse(o => {
        o.geometry?.dispose();
        for (const mat of [o.material].flat()) {
          mat?.map?.dispose();
          mat?.dispose();
        }
      });
      renderer.dispose();
      renderer.domElement.remove();
      axisGroups = []; anchorMarkers = []; strutPool = [];
      colliderByName = {}; hubMeshes = {};
      scene = camera = renderer = view = null;
    };
  };

  /**
   * Apply pose from Motus.NET / Blazor.
   * payload: robot world transforms, jaw offsets, scene poses, overlays and contact names.
   * hitParts are Motus contact body names (URDF collision names, 'pole', 'strut', 'ground', mount parts).
   */
  var hubMeshes = {};
  var structuralOverlay;
  function showStructuralField(field) {
    if (structuralOverlay) {
      scene.remove(structuralOverlay);
      structuralOverlay.children.forEach(function (line) {
        line.geometry.dispose();
        line.material.dispose();
      });
      structuralOverlay = null;
    }
    if (!field) return;
    structuralOverlay = new THREE.Group();
    structuralOverlay.name = 'Warren sampled displacement';
    field.curves.forEach(function (curve) {
      [0, field.scale].forEach(function (scale) {
        var points = curve.Points.map(function (p) {
          return new THREE.Vector3(p[0] + scale*p[3], p[1] + scale*p[4], p[2] + scale*p[5]);
        });
        var material = scale
          ? new THREE.LineBasicMaterial({color: 0xa9acf2, depthTest: false, depthWrite: false})
          : new THREE.LineDashedMaterial({color: 0x27dbff, dashSize: .009, gapSize: .005, depthTest: false, depthWrite: false});
        var line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), material);
        line.name = curve.Member;
        line.renderOrder = scale ? 1002 : 1001;
        line.computeLineDistances();
        structuralOverlay.add(line);
      });
    });
    scene.add(structuralOverlay);
  }

  var supportOverlay = null;
  var supportSelectCallback = null;

  window.registerBambooSupportCallback = function (dotNetRef) {
    supportSelectCallback = dotNetRef || null;
  };

  function disposeGroup(group) {
    if (!group) return;
    group.traverse(function (obj) {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        if (obj.material.map) obj.material.map.dispose();
        obj.material.dispose();
      }
    });
  }

  function makeSupportBadge(kind) {
    var c = document.createElement('canvas');
    c.width = 256;
    c.height = 64;
    var ctx = c.getContext('2d');
    var isLimit = kind === 'limit';
    var fg = isLimit ? '#F45536' : '#F0963A';
    var word = isLimit ? 'LIMIT' : 'UPLIFT';
    ctx.fillStyle = 'rgba(9, 10, 12, 0.92)';
    ctx.fillRect(2, 6, 252, 52);
    ctx.strokeStyle = fg;
    ctx.lineWidth = 3;
    ctx.strokeRect(2, 6, 252, 52);
    ctx.fillStyle = fg;
    ctx.beginPath();
    if (isLimit) {
      // Octagon glyph for P1 LIMIT
      ctx.moveTo(24, 14); ctx.lineTo(40, 14); ctx.lineTo(50, 24); ctx.lineTo(50, 40);
      ctx.lineTo(40, 50); ctx.lineTo(24, 50); ctx.lineTo(14, 40); ctx.lineTo(14, 24);
    } else {
      // Triangle glyph for P2 UPLIFT
      ctx.moveTo(32, 13); ctx.lineTo(51, 49); ctx.lineTo(13, 49);
    }
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = '#000000';
    ctx.font = 'bold 24px "IBM Plex Mono", ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('!', 32, isLimit ? 33 : 37);
    ctx.fillStyle = fg;
    ctx.font = '600 24px "IBM Plex Mono", ui-monospace, monospace';
    ctx.textAlign = 'left';
    ctx.fillText(word, 64, 33);
    var tex = new THREE.CanvasTexture(c);
    var mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false, depthWrite: false });
    var spr = new THREE.Sprite(mat);
    spr.scale.set(0.095, 0.024, 1);
    spr.renderOrder = 1005;
    return spr;
  }

  function addReactionArrow(parent, origin, rx, ry, rz, colorHex, nodeId) {
    var mag = Math.hypot(rx, ry, rz);
    if (!(mag > 1e-6)) return;
    // Monotonically scaled & clamped arrow length (m)
    var len = Math.max(0.028, Math.min(0.088, 0.024 + 0.018 * Math.log10(1 + mag)));
    var dir = new THREE.Vector3(rx / mag, ry / mag, rz / mag);
    var headLen = Math.min(0.018, len * 0.35);
    var shaftLen = Math.max(0.008, len - headLen);
    var arrow = new THREE.Group();
    arrow.position.copy(origin);
    var quat = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    arrow.quaternion.copy(quat);

    var mat = new THREE.MeshBasicMaterial({ color: colorHex, depthTest: false, depthWrite: false });
    var shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0022, 0.0022, shaftLen, 10), mat);
    shaft.position.y = shaftLen * 0.5;
    shaft.renderOrder = 1003;
    shaft.userData.supportNodeId = nodeId;
    arrow.add(shaft);

    var head = new THREE.Mesh(new THREE.ConeGeometry(0.0062, headLen, 12), mat.clone());
    head.position.y = shaftLen + headLen * 0.5;
    head.renderOrder = 1003;
    head.userData.supportNodeId = nodeId;
    arrow.add(head);

    parent.add(arrow);
  }

  function showTemporarySupports(supports) {
    if (supportOverlay) {
      scene.remove(supportOverlay);
      disposeGroup(supportOverlay);
      supportOverlay = null;
    }
    if (!supports || !supports.length) return;
    supportOverlay = new THREE.Group();
    supportOverlay.name = 'Warren temporary supports';

    supports.forEach(function (s) {
      if (!s || !s.position || s.position.length < 3) return;
      var x = s.position[0], y = s.position[1], z = s.position[2];
      var nodePos = new THREE.Vector3(x, y, z);
      var prop = new THREE.Group();
      prop.name = 'support-' + s.nodeId;
      prop.userData.supportNodeId = s.nodeId;

      if (s.active) {
        // Matte graphite vertical strut from node to ground Y = 0
        if (y > 0.002) {
          var strutMat = new THREE.MeshStandardMaterial({
            color: 0x8a8c91, roughness: 0.9, metalness: 0.05
          });
          var strut = new THREE.Mesh(new THREE.CylinderGeometry(0.0045, 0.0045, y, 12), strutMat);
          strut.position.set(x, y * 0.5, z);
          strut.userData.supportNodeId = s.nodeId;
          prop.add(strut);

          var foot = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.012, 0.003, 14), strutMat.clone());
          foot.position.set(x, 0.0015, z);
          foot.userData.supportNodeId = s.nodeId;
          prop.add(foot);
        }

        // Node collar + status rim (inner rim stays visible inside any selection outline)
        var isLimit = !!s.limitBreach;
        var isUplift = !isLimit && !!s.uplift;
        var collarColor = isLimit ? 0xf45536 : (isUplift ? 0xf0963a : 0x8a8c91);
        var collarMat = (isLimit || isUplift)
          ? new THREE.MeshBasicMaterial({ color: collarColor, depthTest: false, depthWrite: false })
          : new THREE.MeshStandardMaterial({ color: collarColor, roughness: 0.85, metalness: 0.05 });
        var collar = new THREE.Mesh(new THREE.TorusGeometry(0.0115, 0.0024, 10, 24), collarMat);
        collar.position.copy(nodePos);
        collar.rotation.x = Math.PI * 0.5;
        if (isLimit || isUplift) collar.renderOrder = 1004;
        collar.userData.supportNodeId = s.nodeId;
        prop.add(collar);

        if (isLimit || isUplift) {
          var badge = makeSupportBadge(isLimit ? 'limit' : 'uplift');
          badge.position.set(x, y + 0.032, z + 0.022);
          badge.userData.supportNodeId = s.nodeId;
          prop.add(badge);
        }

        // Signed resultant reaction arrow (sparse overview: 1 arrow per active prop)
        if (s.reactionN && s.reactionN.length >= 3) {
          var vecColor = isLimit ? 0xf45536 : (isUplift ? 0xf0963a : 0xdadadd);
          addReactionArrow(prop, nodePos, s.reactionN[0], s.reactionN[1], s.reactionN[2], vecColor, s.nodeId);
        }
      } else {
        // Released prop: ghosted dashed vertical hairline + muted ring in #3C3D41 at 0.35 opacity
        if (y > 0.002) {
          var ghostGeo = new THREE.BufferGeometry().setFromPoints([
            new THREE.Vector3(x, 0, z),
            nodePos
          ]);
          var ghostMat = new THREE.LineDashedMaterial({
            color: 0x3c3d41, dashSize: 0.008, gapSize: 0.006, transparent: true, opacity: 0.35
          });
          var ghostLine = new THREE.Line(ghostGeo, ghostMat);
          ghostLine.computeLineDistances();
          ghostLine.userData.supportNodeId = s.nodeId;
          prop.add(ghostLine);
        }
        var ringMat = new THREE.MeshBasicMaterial({
          color: 0x3c3d41, transparent: true, opacity: 0.35
        });
        var ring = new THREE.Mesh(new THREE.TorusGeometry(0.0115, 0.0018, 8, 20), ringMat);
        ring.position.copy(nodePos);
        ring.rotation.x = Math.PI * 0.5;
        ring.userData.supportNodeId = s.nodeId;
        prop.add(ring);
      }

      // Selected prop: outer Ultramarine #3A3CFF ring outside the status rim (never covers status)
      if (s.selected) {
        var selMat = new THREE.MeshBasicMaterial({
          color: 0x3a3cff, depthTest: false, depthWrite: false
        });
        var selRing = new THREE.Mesh(new THREE.TorusGeometry(0.017, 0.003, 10, 28), selMat);
        selRing.position.copy(nodePos);
        selRing.rotation.x = Math.PI * 0.5;
        selRing.renderOrder = 1004;
        selRing.userData.supportNodeId = s.nodeId;
        prop.add(selRing);
      }

      supportOverlay.add(prop);
    });

    scene.add(supportOverlay);
  }

  function tryPickSupport(e) {
    if (!supportOverlay || !supportSelectCallback || !camera || !renderer) return;
    var rect = renderer.domElement.getBoundingClientRect();
    if (!(rect.width > 0 && rect.height > 0)) return;
    var ndc = new THREE.Vector2(
      ((e.clientX - rect.left) / rect.width) * 2 - 1,
      -((e.clientY - rect.top) / rect.height) * 2 + 1
    );
    var raycaster = new THREE.Raycaster();
    raycaster.setFromCamera(ndc, camera);
    var hits = raycaster.intersectObjects(supportOverlay.children, true);
    for (var i = 0; i < hits.length; i++) {
      var id = hits[i].object && hits[i].object.userData && hits[i].object.userData.supportNodeId;
      if (id) {
        supportSelectCallback.invokeMethodAsync('OnSupportNodeSelected', id);
        return;
      }
    }
  }

  window.setBambooPose = function (payloadJson) {
    if (!ready) return;
    var p = typeof payloadJson === 'string' ? JSON.parse(payloadJson) : payloadJson;
    showStructuralField(p.structural);
    showTemporarySupports(p.supports);
    if (p.hubs) Object.keys(hubMeshes).forEach(function (k) {
      var h = hubMeshes[k];
      h.mesh.visible = h.fixed || p.hubs.indexOf(k) >= 0;
    });
    // Grounded base swapping: the L-grip mount pose is FK from whichever gripper is clamped (full pose).
    if (anchorGroup) {
      var list = p.anchors || (p.anchor ? [p.anchor] : []);
      anchorMarkers.forEach(function (m, idx) {
        var a = list[idx];
        if (!a || !a.p) {
          m.ring.visible = false;
          if (m.label) m.label.visible = false;
          return;
        }
        m.ring.visible = true;
        m.ring.position.set(a.p[0], a.p[1], a.p[2]);
        // Torus lies in its XY plane: turn its normal (+Z) onto the clamped slot axis.
        var ax = new THREE.Vector3(a.axis[0], a.axis[1], a.axis[2]).normalize();
        m.ring.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), ax);
        var text = a.held ? a.gripper + ' holds cane' : a.gripper + ' clamped on ' + a.on + (a.isBase ? ' (base)' : '');
        if (text !== m.text) {
          if (m.label) scene.remove(m.label);
          m.label = makePlaneLabel(text);
          m.label.scale.set(0.2, 0.04, 1);
          scene.add(m.label);
          m.text = text;
        }
        // Labels sit above their ring. A later label whose on-screen box would overlap an earlier one (rings close
        // together, e.g. the cane just lifted next to the base clamp) is pushed up until the boxes are apart.
        var lpos = new THREE.Vector3(a.p[0], a.p[1] + 0.06, a.p[2]);
        camera.updateMatrixWorld();
        var hw = m.label.scale.x / 2, hh = m.label.scale.y / 2;
        function toCam(v) { return v.clone().applyMatrix4(camera.matrixWorldInverse); }
        function overlaps(pa, pb) {
          var ca = toCam(pa), cb = toCam(pb);
          var za = Math.max(1e-3, -ca.z), zb = Math.max(1e-3, -cb.z);
          return Math.abs(ca.x / za - cb.x / zb) < hw / za + hw / zb && Math.abs(ca.y / za - cb.y / zb) < hh / za + hh / zb + 0.004;
        }
        for (var guard = 0; guard < 40; guard++) {
          var hit = false;
          for (var pi = 0; pi < idx; pi++) {
            var o = anchorMarkers[pi];
            if (o.label && o.label.visible && overlaps(o.label.position, lpos)) { hit = true; break; }
          }
          if (!hit) break;
          lpos.y += 0.01;
        }
        m.label.position.copy(lpos);
        m.label.visible = true;
      });
    }
    const robot = p.robot;
    for (const [node, name] of [[mount,'mount'], [j1,'link_1'], [j2,'link_2'], [j3,'link_3'],
                                [j4,'link_4'], [j5,'link_5'], [jaw,'tool0']]) {
      if (robot.links[name]?.length !== 16 || !robot.links[name].every(Number.isFinite))
        throw new Error('Missing Motus transform for ' + name);
      node.matrixAutoUpdate = false;
      node.matrix.set(...robot.links[name]);
      node.matrixWorldNeedsUpdate = true;
    }
    lNeg.position.x = -robot.left;
    lPos.position.x = robot.left;
    rNeg.position.x = -robot.right;
    rPos.position.x = robot.right;
    // Update the underlying tints. An active Motus collision still wins on the rendered mesh.
    [p.leftClosed, p.rightClosed].forEach(function (closed, i) {
      gripPigments[i].forEach(function (pigment) {
        pigment.value.copy(closed ? gripClosed : pigment.open);
      });
    });
    renderer.domElement.dataset.motusPose = 'ready';
    if (p.struts && p.struts.length) {
      ensureStrutPool(p.struts.length);
      for (var i = 0; i < strutPool.length; i++) {
        if (i < p.struts.length) {
          var s = p.struts[i];
          strutPool[i].visible = true;
          applyPose7(strutPool[i], s.pose);
          if (s.name) registerCollider(s.name, [strutPool[i]]);
        } else {
          strutPool[i].visible = false;
        }
      }
    } else {
      setStrutPose(p.strut);
      for (var j = 1; j < strutPool.length; j++) strutPool[j].visible = false;
      if (strutPool[0]) strutPool[0].visible = !!p.strut;
    }
    if (typeof p.axesVisible === 'boolean') {
      frameRoot.visible = p.axesVisible;
      axisGroups.forEach(function (g) { g.visible = p.axesVisible; });
    }
    if (p.hitParts && p.hitParts.length) showHits(p.hitParts);
    else clearTints();
  };

  function applyPose7(mesh, pose) {
    if (!pose || pose.length < 7) return;
    mesh.position.set(pose[0], pose[1], pose[2]);
    mesh.quaternion.set(pose[3], pose[4], pose[5], pose[6]);
  }

  function ensureStrutPool(n) {
    while (strutPool.length < n) {
      var mesh = makeStrutMesh();
      scene.add(mesh);
      strutPool.push(mesh);
    }
  }

  /** tasksJson: [{ id, planes:[{name,x,y0,z,pitch,yaw?,yMm}] }] */
  // Pick/place frame labels are shown only for the member being built (null: none, e.g. during the walk).
  var activeFrameMember = null;
  window.setBambooActiveMember = function (id) {
    activeFrameMember = id == null || id === '' ? null : String(id);
    if (!frameRoot) return;
    frameRoot.traverse(function (o) {
      if (o.isSprite && o.userData && 'member' in o.userData)
        o.visible = activeFrameMember != null && o.userData.member === activeFrameMember;
    });
  };

  window.setBambooFrames = function (tasksJson) {
    if (!ready || !frameRoot) return;
    var tasks = typeof tasksJson === 'string' ? JSON.parse(tasksJson) : tasksJson;
    while (frameRoot.children.length) frameRoot.remove(frameRoot.children[0]);
    (tasks || []).forEach(function (task) {
      (task.planes || []).forEach(function (pl) {
        var yMm = Number(pl.yMm);
        if (!isFinite(yMm)) yMm = 0;
        var holder = new THREE.Group();
        holder.position.set(pl.x, pl.y0 + yMm / 1000, pl.z);
        holder.rotation.y = (pl.yaw || 0) * DEG;
        var axes = new THREE.Group();
        axes.rotation.x = (pl.pitch || 0) * DEG;
        var L = 0.03;
        function axis(dx, dy, dz, color) {
          var geo = new THREE.BufferGeometry().setFromPoints([
            new THREE.Vector3(0, 0, 0),
            new THREE.Vector3(dx, dy, dz)
          ]);
          axes.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: color })));
        }
        axis(L, 0, 0, 0xff3355);
        axis(0, L, 0, 0x3ddc6a);
        axis(0, 0, L, 0x4aa3ff);
        holder.add(axes);
        var lab = makePlaneLabel(String(task.id) + ':' + pl.name);
        lab.position.set(0.01, 0.02, 0);
        lab.scale.set(0.066, 0.017, 1); // small: clamp / hold labels must stay readable over them
        lab.userData.member = task.obj == null ? null : String(task.obj);
        lab.visible = activeFrameMember != null && lab.userData.member === activeFrameMember;
        holder.add(lab);
        frameRoot.add(holder);
      });
    });
  };

  window.fetchFile = async function (path) {
    var response = await fetch(path);
    return await response.text();
  };

  // ---- ANDURA chrome (presentation only): top-line clock and the P1 acknowledge confirm (hard rule 8). ----
  function tickClock() {
    var el = document.getElementById('andura-clock');
    if (el) el.textContent = new Date().toTimeString().slice(0, 8);
  }
  setInterval(tickClock, 1000);
  // Acknowledging only silences this simulated alarm's pulse; it never clears a collision.
  var ackDialogRow = null;
  function canAck(row) {
    return row && row.isConnected && !row.hasAttribute('data-acked');
  }
  function ackRow(row) {
    if (!canAck(row)) return;
    row.setAttribute('data-acked', '');
    row.querySelector('.ack-word').textContent = 'ACKED';
    row.querySelectorAll('.acts button').forEach(function (b) { b.setAttribute('aria-disabled', 'true'); });
  }
  window.anduraConfirmAck = function (button) {
    var row = button.closest('.p1');
    var dialog = document.getElementById('ack');
    if (!canAck(row) || !dialog || dialog.open || !button.getClientRects().length) return;
    ackDialogRow = row;
    dialog.showModal();
  };
  window.anduraAcked = function () {
    var dialog = document.getElementById('ack');
    if (!dialog || !dialog.open) return;
    dialog.close();
    ackRow(ackDialogRow);
    ackDialogRow = null;
  };

  var hold = null;
  function cancelHold() {
    if (!hold) return;
    clearTimeout(hold.timer);
    hold.button.removeAttribute('data-holding');
    hold.button.removeAttribute('data-hold-ready');
    hold = null;
  }
  function beginHold(button, pointerId, key) {
    var row = button.closest('.p1');
    if (hold || !canAck(row) || !button.getClientRects().length) return;
    var duration = parseFloat(getComputedStyle(button).getPropertyValue('--andura-motion-duration-hold'));
    if (!Number.isFinite(duration) || duration <= 0) return;
    hold = { button: button, row: row, pointerId: pointerId, key: key,
      started: performance.now(), duration: duration };
    button.setAttribute('data-holding', '');
    hold.timer = setTimeout(function () {
      if (canAck(row)) button.setAttribute('data-hold-ready', '');
    }, duration);
  }
  function finishHold() {
    var done = hold;
    cancelHold();
    if (done && done.button.getClientRects().length && performance.now() - done.started >= done.duration)
      ackRow(done.row);
  }
  function inside(e, button) {
    var r = button.getBoundingClientRect();
    return e.clientX >= r.left && e.clientX < r.right && e.clientY >= r.top && e.clientY < r.bottom;
  }
  document.addEventListener('pointerdown', function (e) {
    var b = e.target.closest('.ack-hold');
    if (b && e.isPrimary && e.button === 0) beginHold(b, e.pointerId, null);
  });
  document.addEventListener('pointermove', function (e) {
    if (hold && e.pointerId === hold.pointerId && !inside(e, hold.button)) cancelHold();
  });
  document.addEventListener('pointerup', function (e) {
    if (!hold || e.pointerId !== hold.pointerId) return;
    if (inside(e, hold.button)) finishHold(); else cancelHold();
  });
  document.addEventListener('pointercancel', function (e) {
    if (hold && e.pointerId === hold.pointerId) cancelHold();
  });
  document.addEventListener('contextmenu', function (e) {
    if (e.target.closest('.ack-hold')) e.preventDefault();
  });
  document.addEventListener('keydown', function (e) {
    if (e.key === 'Escape') { cancelHold(); return; }
    var b = e.target.closest('.ack-hold');
    if (!b || (e.key !== ' ' && e.key !== 'Enter')) return;
    e.preventDefault();
    if (!e.repeat) beginHold(b, null, e.key);
  });
  document.addEventListener('keyup', function (e) {
    if (!hold || hold.key !== e.key) return;
    e.preventDefault();
    finishHold();
  });
  document.addEventListener('focusout', function (e) {
    if (hold && hold.key && e.target === hold.button) cancelHold();
  });
  document.addEventListener('visibilitychange', function () { if (document.hidden) cancelHold(); });
  window.addEventListener('blur', cancelHold);
})();
