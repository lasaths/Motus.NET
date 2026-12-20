export async function create(view, names, boxes) {
    const read = async file => {
        const response = await fetch(new URL('ur10e-data/' + file, document.baseURI));
        if (!response.ok) throw new Error('Missing UR10e asset ' + file);
        return response;
    };
    const [parts, data] = await Promise.all([
        read('links.json').then(r => r.json()), read('links.bin').then(r => r.arrayBuffer())
    ]);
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
    const style = getComputedStyle(document.documentElement);
    const robot = role => clay(style.getPropertyValue('--motus-robot-' + role).trim());
    const body = robot('body'), joint = robot('joint'), contact = robot('contact');
    const gripColour = state => style.getPropertyValue('--motus-grip-' + state).trim();
    const gripOpen = gripColour('open'), gripClosed = gripColour('closed');
    const toolHousing = clay(gripOpen);
    const white = clay(0xe9e7e2), grey = clay(0x474853), gold = clay(0xf0af42);
    function mesh(parent, geometry, material, x, y, z) {
        const obj = new T.Mesh(geometry, material);
        obj.position.set(x, y, z);
        parent.add(obj);
        return obj;
    }
    function box(parent, mat, size, pos) {
        return mesh(parent, new T.BoxGeometry(...size), mat, ...pos);
    }
    let offset = 0;
    for (const {name, vertices, indices} of parts) {
        if (!nodes[name]) throw new Error('Unknown URDF link ' + name);
        const geometry = new T.BufferGeometry();
        geometry.setAttribute('position', new T.BufferAttribute(new Float32Array(data, offset, vertices*3), 3));
        offset += vertices*12;
        geometry.setIndex(new T.BufferAttribute(new Uint32Array(data, offset, indices), 1));
        offset += indices*4;
        geometry.computeVertexNormals();
        const material = name === 'robotiq_base' ? toolHousing :
            /^robotiq_.*finger/.test(name) ? contact :
            /shoulder|wrist_2|knuckle|adapter/.test(name) ? joint : body;
        mesh(nodes[name], geometry, material, 0, 0, 0);
    }
    if (offset !== data.byteLength || parts.length !== 17) throw new Error('Invalid CAD assembly');
    view.dataset.cadLinks = String(parts.length);
    const objects = new Map(boxes.map(b => [b.name,
        box(scene, b.name === 'block' ? gold : grey, b.size, b.position)]));
    const block = objects.get('block');
    for (const b of boxes.filter(b => b.name !== 'block')) {
        const [x,y,z] = b.position;
        mesh(scene, new T.RingGeometry(.094,.097,64), white, x,y,z+b.size[2]/2+.0002);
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
        show(frame, follow, closed) {
            tracking = follow;
            toolHousing.color.set(closed ? gripClosed : gripOpen);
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
