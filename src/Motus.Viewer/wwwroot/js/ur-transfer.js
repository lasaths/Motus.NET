// A meshless URDF provides the link frames. Dimensions below describe
// illustrative housings only and are never passed to a collision checker.
export function create(view, names, inset) {
    const T = window.THREE;
    const scene = new T.Scene();
    const camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.01, 12);
    camera.up.set(0, 0, 1);
    const renderer = new T.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setClearColor(0x000000);
    view.appendChild(renderer.domElement);
    const links = names.map(name => {
        const node = new T.Group();
        node.matrixAutoUpdate = false;
        node.name = name;
        scene.add(node);
        return node;
    });
    const nodes = Object.fromEntries(links.map(n => [n.name, n]));
    const clay = color => new T.MeshPhongMaterial({ color, shininess: 12, specular: 0x19191d });
    const white = clay(0xe9e7e2), lilac = clay(0xa78cd9), pink = clay(0xf366a0);
    const grey = clay(0x474853), dark = clay(0x202126), gold = clay(0xf0af42);
    function mesh(parent, geometry, material, x, y, z) {
        const obj = new T.Mesh(geometry, material);
        obj.position.set(x, y, z);
        parent.add(obj);
        return obj;
    }
    function box(parent, mat, size, pos) {
        return mesh(parent, new T.BoxGeometry(...size), mat, ...pos);
    }
    function shaft(parent, mat, radius, length, pos, axis = 'z') {
        const obj = mesh(parent, new T.CylinderGeometry(radius, radius, length, 48), mat, ...pos);
        if (axis === 'z') obj.rotation.x = Math.PI / 2;
        if (axis === 'x') obj.rotation.z = Math.PI / 2;
        return obj;
    }
    function cap(parent, r, z) {
        shaft(parent, lilac, r, 0.016, [0,0,z]);
        shaft(parent, grey, r * 0.48, 0.018, [0,0,z]);
    }

    shaft(scene, grey, .132, .023, [0,0,.0115]);
    shaft(scene, white, .09, .153, [0,0,.099]);
    shaft(nodes.shoulder_link, white, .091, .218, [0,-.036,0], 'y');
    shaft(nodes.upper_arm_link, white, .078, .132, [0,0,.146]);
    cap(nodes.upper_arm_link, .071, .215);
    function arm(link, length, offset, radius) {
        shaft(link, white, radius, length, [-length/2,0,offset], 'x');
        for (const x of [-.088, .088-length])
            shaft(link, grey, radius+.002, .012, [x,0,offset], 'x');
    }
    arm(nodes.upper_arm_link, .6127, .146, .055);
    shaft(nodes.forearm_link, white, .073, .246, [0,0,.087]);
    cap(nodes.forearm_link, .066, .214);
    cap(nodes.forearm_link, .066, -.04);
    arm(nodes.forearm_link, .57155, .027, .045);
    shaft(nodes.wrist_1_link, white, .059, .233, [0,0,-.067]);
    cap(nodes.wrist_1_link, .053, -.187);
    shaft(nodes.wrist_2_link, white, .055, .212, [0,0,-.060]);
    cap(nodes.wrist_2_link, .049, .049);
    shaft(nodes.wrist_3_link, white, .051, .114, [0,0,-.057]);
    shaft(nodes.tool0, grey, .049, .018, [0,0,.006]);
    shaft(nodes.robotiq_base, pink, .042, .047, [0,0,.025]);
    box(nodes.robotiq_base, grey, [.082,.049,.024], [0,0,.048]);
    for (const side of ['left','right']) {
        const sign = side === 'left' ? 1 : -1;
        const part = name => nodes['robotiq_' + side + '_' + name];
        box(part('knuckle'), pink, [.039,.021,.013], [sign*.016,0,-.002]);
        box(part('finger'), pink, [.013,.021,.051], [sign*.003,0,.023]).rotation.y = sign*.119;
        box(part('inner_knuckle'), grey, [.009,.014,.046], [sign*.018,0,.016]).rotation.y = sign*.80;
        const tip = part('finger_tip');
        shaft(tip, grey, .009, .024, [0,0,0], 'y');
        box(tip, pink, [.015,.024,.052], [sign*(.012-inset),0,.022]);
        box(tip, dark, [.006,.026,.032], [sign*(.003-inset),0,.035]);
    }
    const block = box(scene, gold, [.06,.06,.085], [.72,-.38,.0925]);
    for (const y of [-.38,.38]) {
        box(scene, grey, [.26,.26,.05], [.72,y,.025]);
        box(scene, dark, [.28,.28,.009], [.72,y,.0045]);
        mesh(scene, new T.RingGeometry(.094,.097,64), white, .72,y,.0502);
    }
    scene.add(new T.HemisphereLight(0xfffaff, 0x88879c, .66));
    function light(color, power, x,y,z) {
        const lamp = new T.DirectionalLight(color, power);
        lamp.position.set(x,y,z);
        scene.add(lamp);
    }
    light(0xfff4ea,.53, 1,-2,4);
    light(0xe1e0ff,.35,-2,2,1);

    let yaw, elevation, scale, tracking = false;
    const target = new T.Vector3(), tool = new T.Vector3();
    function draw() {
        const w = view.clientWidth, h = view.clientHeight;
        if (!w || !h) return;
        const radius = scale * (tracking ? .27 : .755);
        camera.right = radius * Math.max(1,w/h);
        camera.left = -camera.right;
        camera.top = radius * Math.max(1,h/w);
        camera.bottom = -camera.top;
        camera.updateProjectionMatrix();
        if (tracking) {
            tool.setFromMatrixPosition(nodes.tool0.matrix);
            target.copy(tool);
            target.z -= .085;
        } else target.set(.4,0,.385);
        camera.position.set(Math.cos(yaw)*Math.cos(elevation), Math.sin(yaw)*Math.cos(elevation),
            Math.sin(elevation)).multiplyScalar(4).add(target);
        camera.lookAt(target);
        renderer.render(scene,camera);
    }
    function reset() { yaw = -1.08; elevation = .42; scale = 1; draw(); }
    const events = new AbortController();
    function on(type, fn) { view.addEventListener(type, fn, {signal:events.signal, passive:false}); }
    function zoom(factor) { scale = Math.min(2.5,Math.max(.22,scale*factor)); draw(); }
    const points = new Map();
    function separation() {
        const [a,b] = points.values();
        return Math.max(1,Math.hypot(a.x-b.x,a.y-b.y));
    }
    on('pointerdown', e => {
        if (e.button || points.size >= 2) return;
        view.setPointerCapture(e.pointerId);
        points.set(e.pointerId, {x:e.clientX,y:e.clientY});
    });
    on('lostpointercapture', e => points.delete(e.pointerId));
    on('pointermove', e => {
        const prev = points.get(e.pointerId);
        if (!prev) return;
        const span = points.size === 2 ? separation() : 0;
        points.set(e.pointerId,{x:e.clientX,y:e.clientY});
        if (span) return zoom(span/separation());
        yaw -= (e.clientX-prev.x)*.006;
        elevation = Math.min(1.54,Math.max(.04,elevation+(e.clientY-prev.y)*.006));
        draw();
    });
    on('wheel', e => { e.preventDefault(); zoom(Math.sign(e.deltaY)>0 ? 1.1 : 1/1.1); });
    on('dblclick', reset);
    on('keydown', e => { if (e.key==='Home') { e.preventDefault(); reset(); } });
    view.style.touchAction = 'none';
    const observer = new ResizeObserver(() => {
        renderer.setSize(view.clientWidth,view.clientHeight);
        draw();
    });
    renderer.setSize(view.clientWidth,view.clientHeight);
    reset();
    observer.observe(view);
    return {
        show(frame, follow) {
            tracking = follow;
            links.forEach((node,i) => {
                node.matrix.set(...frame.links[i]);
                node.matrixWorldNeedsUpdate = true;
            });
            block.position.fromArray(frame.block);
            draw();
        },
        dispose() {
            events.abort();
            observer.disconnect();
            scene.traverse(o => { if (o.isMesh) { o.geometry.dispose(); o.material.dispose(); } });
            renderer.dispose();
            renderer.domElement.remove();
        }
    };
}
