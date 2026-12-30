// --- CONFIG ---
const L1 = 180.0, L2 = 180.0, L3 = 15.0;
const VISUAL_TOOL_RADIUS = 20.0;
const MAX_REACH = 360.0;
const ARM_WIDTH = 95.0, ARM_WIDTH_END = 95.0;
const P_WIDTH = 130, P_LENGTH = 120, P_OFFSET_Y = -55;
const S_MIN = -90, S_MAX = 90, E_MIN = -180, E_MAX = 180;
const Z_MIN = 0, Z_MAX = 180;
const COLLISION_WRIST_RADIUS = 35.0;

// Physics Variables (Units: deg/s, deg/s^2, mm/s, mm/s^2)
let velS = 100, accS = 100;
let velE = 100, accE = 100;
let velZ = 40, accZ = 30;
const VEL_SERVO_W = 180.0;
const VEL_SERVO_C = 200.0;

const STEPS_PER_DEG = 39.6;
const STEPS_PER_MM = 200;

// State
let ghost = { s: 0, e: 0, z: 100, w: 0, c: 0 };
let real = { s: 0, e: 0, z: 100, w: 0, c: 0 };
let anim = { active: false, start: 0, maxDuration: 0, from: {}, to: {}, times: {} };
// Ruta visualizada en el planner
let previewPath = [];

// SAFETY STATE
let motorsOn = false;
let isDebugMode = false;

let port, writer, reader, isConnected = false, isPolling = false, pollInterval = null;
let readerStreamClosed = null;
let isRecording = false, sequence = [], isPlayingSequence = false;
let isSyncing = false;
let ghostElbowPos = { x: 0, y: 0 };
let draggingXY = false, draggingZ = false, draggingElbow = false;
let editingIndex = -1;
let motionMode = 1; // Default: Z-Priority
let explicitStop = false; // Track if STOP was pressed manually

// --- UTILS ---
function log(msg) {
    const c = document.getElementById('console');
    if (c) {
        c.innerHTML += `<div>${msg}</div>`;
        c.scrollTop = c.scrollHeight;
    }
    console.log(msg);
}

async function send(cmd) {
    if (isConnected && writer) {
        try {
            await writer.write(cmd + '\n');
        } catch (e) {
            console.error("Send error:", e);
            handleDisconnect();
        }
    } else if (isDebugMode) {
        log("SIM SEND: " + cmd);
    }
}

function startPolling() {
    if (pollInterval) clearInterval(pollInterval);
    isPolling = true;
    const ind = document.getElementById('monIndicator');
    if (ind) ind.style.display = 'inline';
    pollInterval = setInterval(() => {
        if (isConnected && !isDebugMode) {
            send("P");
        }
    }, 150);
}

function stopPolling() {
    isPolling = false;
    if (pollInterval) {
        clearInterval(pollInterval);
        pollInterval = null;
    }
    const ind = document.getElementById('monIndicator');
    if (ind) ind.style.display = 'none';
}

// UI Refs
const cvsPlanXY = document.getElementById('cvsPlanXY'), ctxPlanXY = cvsPlanXY.getContext('2d');

// --- THREE.JS VARIABLES ---
let renderer, scene, camera;
// Materiales globales para poder cambiar su color en colisión
let matBase, matLink1, matLink2, matJoint, matTool;

let robotParts = {
    zGroup: null,
    shoulderGroup: null,
    elbowGroup: null,
    clawGroup: null
};
let ghostParts = null;
let camOrbit = { theta: 0.8, phi: 1.0, radius: 800, dragging: false, lastX: 0, lastY: 0, target: new THREE.Vector3(0, 150, 0) };

// --- INITIALIZATION ---
function init3D() {
    const canvas = document.getElementById('cvsSim');
    const width = canvas.parentElement.clientWidth;
    const height = canvas.parentElement.clientHeight;

    // 1. Renderer
    renderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true, alpha: true });
    renderer.setSize(width, height);
    renderer.setPixelRatio(window.devicePixelRatio);
    renderer.setClearColor(0x000000, 0);

    // 2. Scene & Camera
    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(45, width / height, 1, 5000);
    updateCamera();

    // 3. Lights
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
    scene.add(ambientLight);
    const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
    dirLight.position.set(200, 500, 200);
    scene.add(dirLight);

    // 4. Environment (Grid)
    const gridHelper = new THREE.GridHelper(1000, 20, 0x444444, 0x222222);
    scene.add(gridHelper);

    // --- ROBOT CONSTRUCTION (SCARA PILLAR TYPE) ---
    // Materials (Globales)
    matBase = new THREE.MeshPhongMaterial({ color: 0x333333 });
    matLink1 = new THREE.MeshPhongMaterial({ color: 0x2ecc71, shininess: 50 });
    matLink2 = new THREE.MeshPhongMaterial({ color: 0xcccccc, shininess: 50 });
    matJoint = new THREE.MeshPhongMaterial({ color: 0x555555 });
    matTool = new THREE.MeshPhongMaterial({ color: 0xe74c3c });

    // Ghost Materials (Transparent)
    const matGhostBase = new THREE.MeshBasicMaterial({ color: 0x555555, transparent: true, opacity: 0.2 });
    const matGhostLink = new THREE.MeshBasicMaterial({ color: 0xaaaaaa, transparent: true, opacity: 0.2 });
    const matGhostTool = new THREE.MeshBasicMaterial({ color: 0xffaaaa, transparent: true, opacity: 0.3 });

    // Build Real Robot
    robotParts = buildRobot(scene, { base: matBase, link1: matLink1, link2: matLink2, joint: matJoint, tool: matTool });

    // Build Ghost Robot
    ghostParts = buildRobot(scene, { base: matGhostBase, link1: matGhostLink, link2: matGhostLink, joint: matGhostBase, tool: matGhostTool });

    setup3DControls(canvas);
}

function buildRobot(scene, mats) {
    let parts = {};

    // A. PILAR CENTRAL
    const pillarHeight = 350;
    const pillarGeo = new THREE.BoxGeometry(P_WIDTH, pillarHeight, P_LENGTH);
    pillarGeo.translate(0, pillarHeight / 2, 0);
    const pillarMesh = new THREE.Mesh(pillarGeo, mats.base);
    scene.add(pillarMesh);

    // Visual Limits
    // (Limits are static, no need to duplicate for ghost, or maybe yes? No, just static scene)
    // We only return moving parts

    // B. GRUPO Z (Carro)
    parts.zGroup = new THREE.Group();
    scene.add(parts.zGroup);

    // Cálculo del Offset S
    const shoulderOffsetZ = P_OFFSET_Y - (P_LENGTH / 2) - 30;

    // Visual del Carro (Bloque conector)
    const carriageWidth = 60;
    const carriageLength = Math.abs(shoulderOffsetZ) + (P_LENGTH / 2);

    const carriageGeo = new THREE.BoxGeometry(carriageWidth, 20, carriageLength);
    carriageGeo.translate(0, 0, shoulderOffsetZ / 2 + (P_LENGTH / 4));
    const carriageMesh = new THREE.Mesh(carriageGeo, mats.base);
    parts.zGroup.add(carriageMesh);

    // C. GRUPO HOMBRO (Rota S)
    parts.shoulderGroup = new THREE.Group();
    parts.shoulderGroup.position.set(0, 15, shoulderOffsetZ);
    parts.zGroup.add(parts.shoulderGroup);

    // Eslabón 1 (Arriba)
    const link1Geo = new THREE.BoxGeometry(ARM_WIDTH, 40, L1);
    link1Geo.translate(0, 0, -L1 / 2);
    const link1Mesh = new THREE.Mesh(link1Geo, mats.link1);
    parts.shoulderGroup.add(link1Mesh);

    // Junta Visual 1
    const joint1Geo = new THREE.CylinderGeometry(60, 60, 50, 32);
    const joint1Mesh = new THREE.Mesh(joint1Geo, mats.joint);
    parts.shoulderGroup.add(joint1Mesh);

    // D. GRUPO CODO (Rota E) - DESPLAZADO HACIA ABAJO
    parts.elbowGroup = new THREE.Group();
    // CAMBIO CRÍTICO: Y = -40. Esto baja el L2 para que pase por debajo del L1
    parts.elbowGroup.position.set(0, -50, -L1);
    parts.shoulderGroup.add(parts.elbowGroup);

    // Eslabón 2 (Abajo)
    const link2Geo = new THREE.BoxGeometry(ARM_WIDTH_END, 35, L2);
    link2Geo.translate(0, 0, -L2 / 2);
    const link2Mesh = new THREE.Mesh(link2Geo, mats.link2);
    parts.elbowGroup.add(link2Mesh);

    // Junta Visual 2 (Eje vertical que conecta L1 y L2)
    const joint2Mesh = new THREE.Mesh(new THREE.CylinderGeometry(60, 60, 95, 32), mats.joint);
    joint2Mesh.position.y = 28;
    parts.elbowGroup.add(joint2Mesh);

    // Junta Visual 3 (Muñeca)
    const jointEndL2Mesh = new THREE.Mesh(new THREE.CylinderGeometry(48, 48, 40, 32), mats.joint);
    jointEndL2Mesh.position.set(0, 0, -L2);
    parts.elbowGroup.add(jointEndL2Mesh);

    // E. GRUPO MUÑECA/GARRA (Rota W)
    parts.clawGroup = new THREE.Group();
    parts.clawGroup.position.set(0, 0, -L2);
    parts.elbowGroup.add(parts.clawGroup);

    // Herramienta
    const toolShaft = new THREE.Mesh(new THREE.CylinderGeometry(10, 10, 60), mats.joint);
    toolShaft.position.y = -30;
    parts.clawGroup.add(toolShaft);

    const toolGeo = new THREE.BoxGeometry(40, 10, 20);
    const toolMesh = new THREE.Mesh(toolGeo, mats.tool);
    toolMesh.position.y = -60;
    parts.clawGroup.add(toolMesh);

    return parts;
}

function update3D(realState) {
    updateRobotPose(robotParts, realState);
    if (ghostParts) updateRobotPose(ghostParts, ghost);

    // Alerta Visual 3D (El robot se pone rojo si choca)
    let safe = isSafe(realState.s, realState.e);
    if (matLink1 && matLink2) {
        matLink1.color.setHex(safe ? 0x2ecc71 : 0xff0000);
        matLink2.color.setHex(safe ? 0xcccccc : 0xff0000);
    }

    renderer.render(scene, camera);
}

function updateRobotPose(parts, state) {
    if (!parts || !parts.zGroup) return;

    // 1. Z (Sube al aumentar valor)
    const baseHeight = 120;
    parts.zGroup.position.y = baseHeight + state.z;

    // 2. Actualizar Rotaciones (INVERTIDAS)
    parts.shoulderGroup.rotation.y = -THREE.Math.degToRad(state.s);
    parts.elbowGroup.rotation.y = -THREE.Math.degToRad(state.e);
    parts.clawGroup.rotation.y = -THREE.Math.degToRad(state.w);
}

function setup3DControls(canvas) {
    canvas.addEventListener('mousedown', e => {
        camOrbit.dragging = true; camOrbit.lastX = e.clientX; camOrbit.lastY = e.clientY; camOrbit.button = e.button;
    });
    window.addEventListener('mouseup', () => camOrbit.dragging = false);
    window.addEventListener('mousemove', e => {
        if (!camOrbit.dragging) return;
        const dx = e.clientX - camOrbit.lastX;
        const dy = e.clientY - camOrbit.lastY;
        camOrbit.lastX = e.clientX; camOrbit.lastY = e.clientY;

        if (camOrbit.button === 0) {
            // ROTATE (Left Click)
            camOrbit.theta -= dx * 0.01; camOrbit.phi -= dy * 0.01;
            camOrbit.phi = Math.max(0.1, Math.min(Math.PI / 2 - 0.1, camOrbit.phi));
        } else if (camOrbit.button === 2) {
            // PAN (Right Click)
            const panSpeed = camOrbit.radius * 0.002;
            const right = new THREE.Vector3();
            camera.getWorldDirection(right);
            right.cross(camera.up).normalize();

            const up = new THREE.Vector3(0, 1, 0);
            up.applyQuaternion(camera.quaternion);

            camOrbit.target.addScaledVector(right, -dx * panSpeed);
            camOrbit.target.addScaledVector(up, dy * panSpeed);
        }
        updateCamera();
    });
    canvas.addEventListener('wheel', e => {
        e.preventDefault(); camOrbit.radius += e.deltaY * 0.5;
        camOrbit.radius = Math.max(100, Math.min(1000, camOrbit.radius));
        updateCamera();
    }, { passive: false });
    canvas.addEventListener('contextmenu', e => e.preventDefault());
}

function updateCamera() {
    const x = camOrbit.radius * Math.sin(camOrbit.phi) * Math.sin(camOrbit.theta);
    const y = camOrbit.radius * Math.cos(camOrbit.phi);
    const z = camOrbit.radius * Math.sin(camOrbit.phi) * Math.cos(camOrbit.theta);
    camera.position.set(x, y, z).add(camOrbit.target);
    camera.lookAt(camOrbit.target);
    renderer.render(scene, camera);
}

// --- RESIZE ---
function resize() {
    const w = cvsPlanXY.parentElement.clientWidth;
    const h = cvsPlanXY.parentElement.clientHeight;
    cvsPlanXY.width = w; cvsPlanXY.height = h;

    const simW = document.getElementById('wrapSim').clientWidth;
    const simH = document.getElementById('wrapSim').clientHeight;
    if (renderer && camera) {
        camera.aspect = simW / simH; camera.updateProjectionMatrix();
        renderer.setSize(simW, simH); update3D(real);
    }

    document.querySelectorAll('.vertical-slider-wrapper').forEach(wrapper => {
        const hs = wrapper.clientHeight;
        const slider = wrapper.querySelector('input');
        if (slider) slider.style.width = hs + 'px';
    });
    drawAll();
}
window.onresize = resize;

// --- MATH & DRAWING (2D) ---
function toRad(d) { return d * Math.PI / 180; }
function toDeg(r) { return r * 180 / Math.PI; }

function calculateFK(s, e) {
    let rS = toRad(-s + 90);
    let rE = toRad(-e);
    let x = L1 * Math.cos(rS) + L2 * Math.cos(rS + rE);
    let y = L1 * Math.sin(rS) + L2 * Math.sin(rS + rE);
    return { x: x, y: y };
}

function checkPoly(poly, box) {
    const polys = [poly, box];
    for (let P of polys) {
        for (let i = 0; i < P.length; i++) {
            let p1 = P[i], p2 = P[(i + 1) % P.length];
            let n = { x: p2.y - p1.y, y: p1.x - p2.x };
            let minA = Infinity, maxA = -Infinity, minB = Infinity, maxB = -Infinity;
            for (let p of poly) { let proj = n.x * p.x + n.y * p.y; minA = Math.min(minA, proj); maxA = Math.max(maxA, proj); }
            for (let p of box) { let proj = n.x * p.x + n.y * p.y; minB = Math.min(minB, proj); maxB = Math.max(maxB, proj); }
            if (maxA < minB || maxB < minA) return false;
        }
    }
    return true;
}
function checkCirc(cx, cy, r) {
    let minX = -P_WIDTH / 2, maxX = P_WIDTH / 2, minY = P_OFFSET_Y - P_LENGTH, maxY = P_OFFSET_Y;
    let cxC = Math.max(minX, Math.min(cx, maxX));
    let cyC = Math.max(minY, Math.min(cy, maxY));
    return ((cx - cxC) ** 2 + (cy - cyC) ** 2) < r ** 2;
}
function getBox() {
    let w = P_WIDTH, h = P_LENGTH, y = P_OFFSET_Y;
    return [{ x: -w / 2, y: y }, { x: w / 2, y: y }, { x: w / 2, y: y - h }, { x: -w / 2, y: y - h }];
}
function getTaperedPoly(x1, y1, x2, y2, w1, w2) {
    let a = Math.atan2(y2 - y1, x2 - x1), sa = Math.sin(a), ca = Math.cos(a);
    let dx1 = sa * w1 / 2, dy1 = ca * w1 / 2, dx2 = sa * w2 / 2, dy2 = ca * w2 / 2;
    return [{ x: x1 - dx1, y: y1 + dy1 }, { x: x1 + dx1, y: y1 - dy1 }, { x: x2 + dx2, y: y2 - dy2 }, { x: x2 - dx2, y: y2 + dy2 }];
}
function isSafe(s, e) {
    let rS = toRad(-s + 90), rE = toRad(-e);
    let x1 = L1 * Math.cos(rS), y1 = L1 * Math.sin(rS);
    let x2 = x1 + L2 * Math.cos(rS + rE), y2 = y1 + L2 * Math.sin(rS + rE);
    let pillar = getBox();
    if (checkPoly(getTaperedPoly(0, 0, x1, y1, ARM_WIDTH, ARM_WIDTH), pillar)) return false;
    if (checkPoly(getTaperedPoly(x1, y1, x2, y2, ARM_WIDTH, ARM_WIDTH_END), pillar)) return false;
    if (checkCirc(x2, y2, COLLISION_WRIST_RADIUS)) return false;
    return true;
}
function solveIK_Smart(tx, ty, currentS, currentE) {
    let dist = Math.sqrt(tx * tx + ty * ty);
    if (dist < 1.0) dist = 1.0;
    if (dist > MAX_REACH - 0.1) { let s = (MAX_REACH - 0.1) / dist; tx *= s; ty *= s; dist = MAX_REACH - 0.1; }
    let c2 = (tx * tx + ty * ty - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    if (c2 > 1) c2 = 1; if (c2 < -1) c2 = -1;
    let th2_1 = -Math.acos(c2);
    let th2_2 = Math.acos(c2);
    const calcSol = (t2) => {
        let t1 = Math.atan2(ty, tx) - Math.atan2(L2 * Math.sin(t2), L1 + L2 * Math.cos(t2));
        let degS = -(t1 * 180 / Math.PI) + 90;
        while (degS <= -180) degS += 360; while (degS > 180) degS -= 360;
        let degE = -(t2 * 180 / Math.PI);
        while (degE <= -180) degE += 360; while (degE > 180) degE -= 360;
        return { s: degS, e: degE };
    };
    let sol1 = calcSol(th2_1);
    let sol2 = calcSol(th2_2);
    let d1 = Math.abs(sol1.e - currentE) + Math.abs(sol1.s - currentS);
    let d2 = Math.abs(sol2.e - currentE) + Math.abs(sol2.s - currentS);
    let bestSol = (d1 < d2) ? sol1 : sol2;
    if (bestSol.s < S_MIN || bestSol.s > S_MAX) { return { valid: false, fallback: true, idealS: bestSol.s }; }
    if (bestSol.e < E_MIN) bestSol.e = E_MIN; if (bestSol.e > E_MAX) bestSol.e = E_MAX;
    if (!isSafe(bestSol.s, bestSol.e)) return { valid: false, col: true };
    return { valid: true, s: bestSol.s, e: bestSol.e };
}

// --- PATH PLANNER SYSTEM ---
// --- PATH PLANNER SYSTEM (MINIMAL) ---
const PathPlanner = {
    checkDirectPath: function (start, end) {
        const STEPS = 40;
        for (let i = 1; i <= STEPS; i++) {
            let t = i / STEPS;
            if (!isSafe(start.s + (end.s - start.s) * t, start.e + (end.e - start.e) * t)) return false;
        }
        return true;
    },

    checkSequence: function (start, points) {
        let current = start;
        for (let p of points) {
            if (!this.checkDirectPath(current, p)) return false;
            current = p;
        }
        return true;
    },

    getRoute: function (start, end) {
        // MODE 1: Z-PRIORITY
        if (motionMode === 1) {
            // FIX: Check if start and end are effectively the same (ignore tiny float diffs)
            if (Math.abs(start.s - end.s) < 0.1 && Math.abs(start.e - end.e) < 0.1 && Math.abs(start.z - end.z) < 1.0) {
                return [end];
            }

            // FIX: If only Z is changing (XY are same), just move Z directly
            if (Math.abs(start.s - end.s) < 0.1 && Math.abs(start.e - end.e) < 0.1) {
                return [end];
            }

            // FIX: Small Move Optimization (Slide)
            // If the move is small (< 10 degrees on both axes), skip the safety lift.
            // This allows for fine adjustments without the annoying up/down motion.
            if (Math.abs(start.s - end.s) < 10.0 && Math.abs(start.e - end.e) < 10.0) {
                return [end];
            }

            // 1. Move Z up to safe height (e.g., 150 or max of start/end)
            // Let's assume 150 is a good "safe" height, or use max(start.z, end.z) + clearance
            // For simplicity and safety: Move Z to MAX(start.z, end.z, 100)
            let safeZ = Math.max(start.z, end.z, 100);

            // Mantener el estado de la garra (c) y muñeca (w) durante el vuelo para no soltar objetos
            let p1 = { ...start, z: safeZ };
            let p2 = { ...end, z: safeZ, w: start.w, c: start.c };

            // Path: Start -> Lift Z -> Move XY (at safe Z) -> Drop Z (y aplicar garra final) -> End
            return [p1, p2, end];
        }

        // MODE 2: INDEPENDENT (Direct)
        if (motionMode === 2) {
            return [end];
        }

        // MODE 0: SYNC (Default Smart Path)
        // 1. Ruta Directa
        if (this.checkDirectPath(start, end)) return [end];

        // 2. Evasión Progresiva (Incrementos pequeños)
        // Probamos desviaciones pequeñas antes de recurrir a movimientos bruscos
        let shifts = [1, -1, 5, -5, 10, -10, 20, -20, 30, -30, 45, -45];
        let candidates = shifts.map(shift => start.e + shift).filter(ang => ang >= -170 && ang <= 170);

        for (let safeE of candidates) {
            let attempt = [{ ...start, e: safeE }, { ...end, e: safeE, w: start.w, c: start.c }, end];
            if (this.checkSequence(start, attempt)) return attempt;
        }

        // 3. Evasión de Emergencia (Solo si todo lo anterior falla)
        const E_RETRACT = 50;
        let emergency = [
            { ...start, e: E_RETRACT },
            { ...start, s: 0, e: E_RETRACT },
            { ...end, s: 0, e: E_RETRACT, w: start.w, c: start.c },
            end
        ];

        if (this.checkSequence(start, emergency)) return emergency;

        return [end]; // Fallback
    }
};

function drawGrid(ctx, scale) {
    ctx.save();
    ctx.strokeStyle = 'rgba(255,255,255,0.08)'; ctx.lineWidth = 1 / scale; ctx.beginPath();
    let step = 50, limit = MAX_REACH + 100;
    for (let i = -limit; i <= limit; i += step) { ctx.moveTo(i, -limit); ctx.lineTo(i, limit); ctx.moveTo(-limit, i); ctx.lineTo(limit, i); }
    ctx.stroke();
    ctx.strokeStyle = 'rgba(0, 150, 255, 0.2)'; ctx.lineWidth = 2 / scale; ctx.beginPath();
    ctx.moveTo(-limit, 0); ctx.lineTo(limit, 0); ctx.moveTo(0, -limit); ctx.lineTo(0, limit); ctx.stroke();
    ctx.beginPath(); ctx.arc(0, 0, 15, 0, Math.PI * 2); ctx.stroke();

    // Grid Values
    ctx.fillStyle = 'rgba(255,255,255,0.4)';
    let fontSize = 10 / scale;
    ctx.font = `${fontSize}px Arial`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";

    for (let i = -limit; i <= limit; i += step) {
        if (i === 0) continue;

        // X Axis
        ctx.save();
        ctx.translate(i, -fontSize * 1.5);
        ctx.scale(1, -1);
        ctx.fillText(i, 0, 0);
        ctx.restore();

        // Y Axis
        ctx.save();
        ctx.translate(-fontSize * 2, i);
        ctx.scale(1, -1);
        ctx.fillText(i, 0, 0);
        ctx.restore();
    }

    ctx.restore();
}

function drawRobot2D(ctx, w, h, st) {
    ctx.clearRect(0, 0, w, h); ctx.save();
    let padding = 250; let scale = Math.min(w, h) / ((MAX_REACH * 2) + padding);
    ctx.translate(w / 2, h / 2); ctx.scale(scale, -scale);
    drawGrid(ctx, scale);

    // --- VISUALIZACIÓN DE RUTA (PREVIEW PATH) ---
    // Si estamos arrastrando, calculamos la ruta desde real hasta ghost
    // Para evitar parpadeo constante, usamos una variable global o recalculamos aquí
    // Calculamos ruta para visualización
    if (Math.abs(ghost.s - real.s) > 0.1 || Math.abs(ghost.e - real.e) > 0.1) {
        let route = PathPlanner.getRoute(real, ghost);

        ctx.lineWidth = 2 / scale;
        ctx.setLineDash([8, 6]);

        let startP = real;

        // Dibujar cada segmento de la ruta planificada
        for (let point of route) {
            // Calcular y dibujar curva de interpolación para este segmento
            const SIM_STEPS = 20;

            let prevRS = toRad(-startP.s + 90);
            let prevRE = toRad(-startP.e);
            let prevX = L1 * Math.cos(prevRS) + L2 * Math.cos(prevRS + prevRE);
            let prevY = L1 * Math.sin(prevRS) + L2 * Math.sin(prevRS + prevRE);

            ctx.beginPath();
            ctx.moveTo(prevX, prevY);

            for (let i = 1; i <= SIM_STEPS; i++) {
                let t = i / SIM_STEPS;
                let s = startP.s + (point.s - startP.s) * t;
                let e = startP.e + (point.e - startP.e) * t;

                let isSegmentSafe = isSafe(s, e);

                let rS = toRad(-s + 90);
                let rE = toRad(-e);
                let px = L1 * Math.cos(rS) + L2 * Math.cos(rS + rE);
                let py = L1 * Math.sin(rS) + L2 * Math.sin(rS + rE);

                ctx.lineTo(px, py);
                // Amarillo si seguro, Rojo si colisión
                ctx.strokeStyle = isSegmentSafe ? 'rgba(255, 255, 0, 0.7)' : 'rgba(255, 0, 0, 0.8)';
                ctx.stroke();
                ctx.beginPath(); // Reset path for next segment color
                ctx.moveTo(px, py);

                prevX = px;
                prevY = py;
            }

            // Dibujar Waypoint (Punto intermedio) si no es el final
            if (point !== route[route.length - 1]) {
                ctx.fillStyle = 'orange';
                ctx.fillRect(prevX - 3, prevY - 3, 6, 6);
            }

            startP = point; // El siguiente segmento empieza aquí
        }
        ctx.setLineDash([]);
    }
    // --------------------------------------------

    let safe = isSafe(st.s, st.e);
    // Alerta Visual
    let colPillar = safe ? '#2a2a2a' : '#522';
    let colStroke = safe ? '#555' : 'red';

    ctx.fillStyle = colPillar; ctx.strokeStyle = colStroke; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.rect(-P_WIDTH / 2, P_OFFSET_Y - P_LENGTH, P_WIDTH, P_LENGTH); ctx.fill(); ctx.stroke();

    let rS = toRad(-st.s + 90), rE = toRad(-st.e), rW = toRad(-st.w);
    let x1 = L1 * Math.cos(rS), y1 = L1 * Math.sin(rS);
    let x2 = x1 + L2 * Math.cos(rS + rE), y2 = y1 + L2 * Math.sin(rS + rE);
    let absW = rS + rE + rW;
    let x3 = x2 + L3 * Math.cos(absW), y3 = y2 + L3 * Math.sin(absW);
    ghostElbowPos = { x: x1, y: y1 };

    ctx.globalAlpha = 0.7;
    // Si hay colisión, todo el brazo se pone rojo
    let colLink = safe ? '#0af' : '#f55';
    let colBody = safe ? '#ccc' : '#f55';
    let colL2 = safe ? '#aaa' : '#f55';

    let a2 = rS + rE;
    let dx = -Math.sin(a2) * ARM_WIDTH / 2, dy = Math.cos(a2) * ARM_WIDTH / 2;
    let dxE = -Math.sin(a2) * ARM_WIDTH_END / 2, dyE = Math.cos(a2) * ARM_WIDTH_END / 2;

    ctx.fillStyle = colL2; ctx.strokeStyle = '#888'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x1 + dx, y1 + dy); ctx.lineTo(x1 - dx, y1 - dy);
    ctx.lineTo(x2 - dxE, y2 - dyE); ctx.lineTo(x2 + dxE, y2 + dyE);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = '#ddd'; ctx.beginPath(); ctx.arc(x2, y2, ARM_WIDTH_END / 2, 0, Math.PI * 2); ctx.fill();

    let cCol = st.c > 50 ? '#f1c40f' : '#e74c3c';
    ctx.strokeStyle = cCol; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(x2, y2); ctx.lineTo(x3, y3); ctx.stroke();

    ctx.strokeStyle = colBody; ctx.lineWidth = ARM_WIDTH; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(x1, y1); ctx.stroke();
    ctx.fillStyle = colLink; ctx.beginPath(); ctx.arc(x1, y1, ARM_WIDTH / 2 - 5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#444'; ctx.beginPath(); ctx.arc(0, 0, ARM_WIDTH / 2 - 10, 0, Math.PI * 2); ctx.fill();

    // Cursor Coordinates
    if (draggingXY || draggingElbow) {
        let pos = calculateFK(st.s, st.e);
        ctx.save();
        let fontSize = 14 / scale;
        ctx.translate(pos.x, pos.y + 25);
        ctx.scale(1, -1);
        ctx.fillStyle = "#ffff00";
        ctx.font = `bold ${fontSize}px monospace`;
        ctx.fillText(`X:${pos.x.toFixed(0)} Y:${pos.y.toFixed(0)}`, 0, 0);
        ctx.restore();
    }

    ctx.restore();
}
function drawAll() {
    drawRobot2D(ctxPlanXY, cvsPlanXY.width, cvsPlanXY.height, ghost);
    update3D(real);
    document.getElementById('sldZ_Real').value = real.z;
    document.getElementById('valZ_Real').innerText = Math.round(real.z);
}

function getM(c, e) {
    let r = c.getBoundingClientRect(); let padding = 250; let sc = Math.min(c.width, c.height) / ((MAX_REACH * 2) + padding);
    return { x: (e.clientX - r.left - c.width / 2) / sc, y: -(e.clientY - r.top - c.height / 2) / sc };
}
cvsPlanXY.onmousedown = e => {
    if (e.button === 2) return;
    let m = getM(cvsPlanXY, e);
    if (Math.hypot(m.x - ghostElbowPos.x, m.y - ghostElbowPos.y) < 40) { draggingElbow = true; cvsPlanXY.style.cursor = "move"; }
    else { draggingXY = true; cvsPlanXY.style.cursor = "crosshair"; }
    handleXY(e);
};
window.onmouseup = () => {
    draggingXY = false; draggingZ = false; draggingElbow = false;
    if (isRecording) addSeq();
    drawAll();
};
cvsPlanXY.onmousemove = e => {
    if (!draggingXY && !draggingElbow) { let m = getM(cvsPlanXY, e); cvsPlanXY.style.cursor = (Math.hypot(m.x - ghostElbowPos.x, m.y - ghostElbowPos.y) < 40) ? "grab" : "crosshair"; }
    if (draggingXY || draggingElbow) handleXY(e);
};
function handleXY(e) {
    let m = getM(cvsPlanXY, e);
    if (draggingElbow) {
        let a = Math.atan2(m.y, m.x) * 180 / Math.PI; let nS = -a + 90;
        while (nS <= -180) nS += 360; while (nS > 180) nS -= 360; nS = Math.max(S_MIN, Math.min(S_MAX, nS));
        if (isSafe(nS, ghost.e)) ghost.s = nS;
    } else {
        let res = solveIK_Smart(m.x, m.y, ghost.s, ghost.e);
        if (res.valid) { ghost.s = res.s; ghost.e = res.e; }
        else if (res.fallback) {
            let clampedS = Math.max(S_MIN, Math.min(S_MAX, res.idealS));
            let rS = toRad(-clampedS + 90);
            let ex = L1 * Math.cos(rS), ey = L1 * Math.sin(rS);
            let dx = m.x - ex, dy = m.y - ey;
            let absL2 = Math.atan2(dy, dx);
            let rE_target = absL2 - rS;
            let degE = -toDeg(rE_target);
            while (degE <= -180) degE += 360; while (degE > 180) degE -= 360;
            if (degE < E_MIN) degE = E_MIN; if (degE > E_MAX) degE = E_MAX;
            if (isSafe(clampedS, degE)) { ghost.s = clampedS; ghost.e = degE; }
        }
    }
    updUI(); drawAll();
}
const sldZ = document.getElementById('sldZ_Ghost');
sldZ.oninput = e => { ghost.z = parseInt(e.target.value); updUI(); drawAll(); if (isRecording) addSeq(); };
const doScroll = (e) => { e.preventDefault(); ghost.z = Math.max(Z_MIN, Math.min(Z_MAX, ghost.z + (e.deltaY < 0 ? 5 : -5))); updUI(); drawAll(); };
cvsPlanXY.addEventListener('wheel', doScroll, { passive: false });
cvsPlanXY.oncontextmenu = e => { e.preventDefault(); ghost.c = ghost.c < 50 ? 100 : 0; updUI(); drawAll(); };

function updUI() {
    let pos = calculateFK(ghost.s, ghost.e);
    if (document.activeElement.id !== 'inX') document.getElementById('inX').value = pos.x.toFixed(1);
    if (document.activeElement.id !== 'inY') document.getElementById('inY').value = pos.y.toFixed(1);

    if (document.activeElement.id !== 'inS') document.getElementById('inS').value = ghost.s.toFixed(1);
    if (document.activeElement.id !== 'inE') document.getElementById('inE').value = ghost.e.toFixed(1);

    document.getElementById('inZ').value = ghost.z;
    document.getElementById('inW').value = ghost.w;
    document.getElementById('sldC').value = ghost.c;
    document.getElementById('sldW').value = ghost.w;
    document.getElementById('valC').innerText = ghost.c + "%";
    document.getElementById('valW').innerText = ghost.w + "°";
    document.getElementById('sldZ_Ghost').value = ghost.z;
    document.getElementById('valZ_Ghost').innerText = ghost.z;
}

['inS', 'inE', 'inZ', 'inW'].forEach(id => {
    document.getElementById(id).oninput = e => {
        let v = parseFloat(e.target.value);
        if (isNaN(v)) return;
        if (id == 'inS') ghost.s = Math.max(S_MIN, Math.min(S_MAX, v));
        if (id == 'inE') ghost.e = Math.max(E_MIN, Math.min(E_MAX, v));
        if (id == 'inZ') ghost.z = Math.max(Z_MIN, Math.min(Z_MAX, v));
        if (id == 'inW') ghost.w = Math.max(0, Math.min(180, v));
        drawAll();
    };
});

['inX', 'inY'].forEach(id => {
    document.getElementById(id).oninput = () => {
        let valX = parseFloat(document.getElementById('inX').value) || 0;
        let valY = parseFloat(document.getElementById('inY').value) || 0;
        let res = solveIK_Smart(valX, valY, ghost.s, ghost.e);
        if (res.valid) {
            ghost.s = res.s; ghost.e = res.e;
            drawAll();
            updUI();
        }
    };
});

// --- ENTER KEY SHORTCUTS ---
// --- GLOBAL ENTER KEY SHORTCUT ---
window.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
        let active = document.activeElement;

        // If focused on Command Input, send command
        if (active.id === 'txtCmd') {
            document.getElementById('btnSendCmd').click();
            return;
        }

        // If focused on Sequence inputs, DO NOTHING (avoid accidental moves)
        if (active.id === 'seqComment' || active.id === 'seqDelay' || active.id === 'sldSpeed') {
            return;
        }

        // Otherwise, trigger "Go To" (Move)
        document.getElementById('btnSendMove').click();

        // Optional: Blur input if it was a coordinate field
        if (['inX', 'inY', 'inZ', 'inS', 'inE', 'inW'].includes(active.id)) {
            active.blur();
        }
    }
});

// --- ESC KEY TO CANCEL EDIT ---
window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && editingIndex !== -1) {
        exitEditMode();
        renderSeq();
    }
});

['mon_velS', 'mon_velE', 'mon_velZ', 'mon_accS', 'mon_accE', 'mon_accZ'].forEach(id => {
    document.getElementById(id).onchange = e => {
        let val = parseFloat(e.target.value);
        if (isNaN(val)) return;
        let cmdPrefix = "";
        switch (id) {
            case 'mon_velS': velS = val; cmdPrefix = "VS"; break;
            case 'mon_velE': velE = val; cmdPrefix = "VE"; break;
            case 'mon_velZ': velZ = val; cmdPrefix = "VZ"; break;
            case 'mon_accS': accS = val; cmdPrefix = "QS"; break;
            case 'mon_accE': accE = val; cmdPrefix = "QE"; break;
            case 'mon_accZ': accZ = val; cmdPrefix = "QZ"; break;
        }
        if ((isConnected || isDebugMode) && cmdPrefix !== "") {
            send(cmdPrefix + val);
            if (isConnected) log("Config Sent: " + cmdPrefix + val);
        }
    };
});

document.getElementById('sldC').oninput = e => { ghost.c = parseInt(e.target.value); updUI(); drawAll(); };
document.getElementById('sldW').oninput = e => { ghost.w = parseInt(e.target.value); updUI(); drawAll(); };

// --- SPEED SLIDER FIX ---
let sldS = document.getElementById('sldSpeed');
sldS.min = "1"; sldS.max = "100"; sldS.step = "1"; sldS.value = "100";
document.getElementById('valSpeed').innerText = "100%";

let lastSpeedSent = 0;
function sendSpeed(force = false) {
    let now = Date.now();
    if (!force && now - lastSpeedSent < 200) return;
    lastSpeedSent = now;
    let v = parseInt(sldS.value);
    let factor = v / 100.0;
    if (isConnected || isDebugMode) {
        let cmd = "F" + factor.toFixed(2);
        log("Sent: " + cmd);
        send(cmd);
    }
}

sldS.oninput = e => {
    let v = parseInt(e.target.value);
    document.getElementById('valSpeed').innerText = v + "%";
    sendSpeed();
};
sldS.onchange = e => {
    sendSpeed(true);
};

document.getElementById('btnRecord').onclick = () => {
    isRecording = !isRecording;
    let b = document.getElementById('btnRecord');
    b.style.background = isRecording ? "#e74c3c" : "#7f8c8d";
};

document.getElementById('btnClearConsole').onclick = () => {
    const c = document.getElementById('console');
    if (c) c.innerHTML = '';
};

document.getElementById('btnAdd').onclick = addSeq;
document.getElementById('btnUpdate').onclick = updateSeq;

document.getElementById('btnClear').onclick = () => { sequence = []; renderSeq(); };

// --- EXPORT / IMPORT ---
document.getElementById('btnExport').onclick = () => {
    if (sequence.length === 0) return alert("No sequence to export");

    let filename = prompt("Enter filename:", "robot_sequence");
    if (filename === null) return; // Cancelled
    if (!filename) filename = "robot_sequence";
    if (!filename.toLowerCase().endsWith(".json")) filename += ".json";

    const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(sequence));
    const downloadAnchorNode = document.createElement('a');
    downloadAnchorNode.setAttribute("href", dataStr);
    downloadAnchorNode.setAttribute("download", filename);
    document.body.appendChild(downloadAnchorNode);
    downloadAnchorNode.click();
    downloadAnchorNode.remove();
};

document.getElementById('btnImport').onclick = () => document.getElementById('fileImport').click();

document.getElementById('fileImport').onchange = (e) => {
    const file = e.target.files[0];
    if (!file) return;
    const fileReader = new FileReader();
    fileReader.onload = (event) => {
        try {
            const imported = JSON.parse(event.target.result);
            if (Array.isArray(imported)) {
                let cleanSeq = [];
                for (let step of imported) {
                    if (typeof step === 'object' && step !== null) {
                        cleanSeq.push({
                            s: typeof step.s === 'number' && isFinite(step.s) ? Math.max(S_MIN, Math.min(S_MAX, step.s)) : 0,
                            e: typeof step.e === 'number' && isFinite(step.e) ? Math.max(E_MIN, Math.min(E_MAX, step.e)) : 0,
                            z: typeof step.z === 'number' && isFinite(step.z) ? Math.max(Z_MIN, Math.min(Z_MAX, step.z)) : 100,
                            w: typeof step.w === 'number' && isFinite(step.w) ? Math.max(0, Math.min(180, step.w)) : 0,
                            c: typeof step.c === 'number' && isFinite(step.c) ? Math.max(0, Math.min(100, step.c)) : 0,
                            f: typeof step.f === 'number' && isFinite(step.f) ? Math.max(0.01, Math.min(1.0, step.f)) : 1.0,
                            m: typeof step.m === 'number' && [0, 1, 2].includes(step.m) ? step.m : 1,
                            d: typeof step.d === 'number' && isFinite(step.d) ? Math.max(0, step.d) : 0,
                            cmt: typeof step.cmt === 'string' ? step.cmt : ""
                        });
                    }
                }
                sequence = cleanSeq;
                renderSeq();
                alert("Sequence imported successfully! (" + sequence.length + " steps)");
            } else {
                alert("Invalid file format: Expected an array of sequence steps");
            }
        } catch (err) {
            alert("Error parsing JSON: " + err.message);
        }
    };
    fileReader.readAsText(file);
    e.target.value = ''; // Reset input
};

function addSeq() {
    console.log("addSeq called");
    let fVal = parseFloat(document.getElementById('sldSpeed').value) / 100.0;
    let dElem = document.getElementById('seqDelay');
    let dVal = dElem ? (parseFloat(dElem.value) || 0) : 0;
    let cmtElem = document.getElementById('seqComment');
    let cmtVal = cmtElem ? cmtElem.value.trim() : "";
    console.log("Values:", { fVal, dVal, motionMode, cmtVal });

    if (sequence.length > 0) {
        let l = sequence[sequence.length - 1];
        if (l.s == ghost.s && l.e == ghost.e && l.z == ghost.z && l.w == ghost.w && l.c == ghost.c && l.f == fVal && l.m == motionMode && l.d == dVal && (l.cmt || "") == cmtVal) {
            console.log("Duplicate step ignored");
            return;
        }
    }
    sequence.push({ ...ghost, f: fVal, m: motionMode, d: dVal, cmt: cmtVal });
    console.log("Step added. New length:", sequence.length);
    if (cmtElem) cmtElem.value = "";
    renderSeq();
}

function updateSeq() {
    if (editingIndex >= 0 && editingIndex < sequence.length) {
        let fVal = parseFloat(document.getElementById('sldSpeed').value) / 100.0;
        let dElem = document.getElementById('seqDelay');
        let dVal = dElem ? (parseFloat(dElem.value) || 0) : 0;
        let cmtElem = document.getElementById('seqComment');
        let cmtVal = cmtElem ? cmtElem.value.trim() : "";
        sequence[editingIndex] = { ...ghost, f: fVal, m: motionMode, d: dVal, cmt: cmtVal };
        exitEditMode();
        renderSeq();
    }
}

function editStep(i) {
    editingIndex = i;
    ghost = { ...sequence[i] };

    // Restore UI for editing
    if (sequence[i].f !== undefined) {
        document.getElementById('sldSpeed').value = Math.round(sequence[i].f * 100);
        document.getElementById('valSpeed').innerText = Math.round(sequence[i].f * 100) + "%";
    }
    if (sequence[i].m !== undefined) {
        motionMode = sequence[i].m;
        document.getElementById('selMotionMode').value = motionMode;
    }

    let dElem = document.getElementById('seqDelay');
    if (dElem) dElem.value = sequence[i].d || 0;
    let cmtElem = document.getElementById('seqComment');
    if (cmtElem) cmtElem.value = sequence[i].cmt || "";

    updUI();
    drawAll();

    document.getElementById('btnAdd').style.display = 'none';
    document.getElementById('btnUpdate').style.display = 'inline-block';

    // Highlight editing item
    renderSeq();
}

function deleteStep(i) {
    sequence.splice(i, 1);
    if (editingIndex === i) exitEditMode();
    else if (editingIndex > i) editingIndex--;
    renderSeq();
}

function exitEditMode() {
    editingIndex = -1;
    let cmtElem = document.getElementById('seqComment');
    if (cmtElem) cmtElem.value = "";
    document.getElementById('btnAdd').style.display = 'inline-block';
    document.getElementById('btnUpdate').style.display = 'none';
}

function moveStep(i, dir) {
    if (dir === -1 && i > 0) {
        [sequence[i], sequence[i - 1]] = [sequence[i - 1], sequence[i]];
        if (editingIndex === i) editingIndex--;
        else if (editingIndex === i - 1) editingIndex++;
    } else if (dir === 1 && i < sequence.length - 1) {
        [sequence[i], sequence[i + 1]] = [sequence[i + 1], sequence[i]];
        if (editingIndex === i) editingIndex++;
        else if (editingIndex === i + 1) editingIndex--;
    }
    renderSeq();
}

function renderSeq() {
    let h = '';
    sequence.forEach((p, i) => {
        let activeClass = (i === editingIndex) ? 'style="border: 1px solid #e67e22; background: #333;"' : '';
        h += `<div class="seq-item" id="sq${i}" ${activeClass}>
            <div style="display:flex; flex-direction:column; margin-right:5px; justify-content:center;">
                <button onclick="moveStep(${i}, -1)" style="font-size:0.6rem; padding:0; line-height:1; background:none; border:none; color:#aaa; cursor:pointer; margin-bottom:1px;">▲</button>
                <button onclick="moveStep(${i}, 1)" style="font-size:0.6rem; padding:0; line-height:1; background:none; border:none; color:#aaa; cursor:pointer;">▼</button>
            </div>
            <div onclick="editStep(${i})" style="cursor:pointer; flex-grow:1;">
                #${i + 1} S:${p.s.toFixed(0)} E:${p.e.toFixed(0)} Z:${p.z} W:${p.w.toFixed(0)} C:${p.c} 
                <span style="color:#f1c40f">F:${(p.f || 1).toFixed(2)} M:${p.m || 0} D:${(p.d || 0).toFixed(1)}s</span>
                ${p.cmt ? `<br><small style="color:#aaa; font-style:italic;">${p.cmt}</small>` : ''}
            </div>
            <button onclick="deleteStep(${i})" style="background:none; border:none; color:#e74c3c; cursor:pointer; font-weight:bold;">×</button>
          </div>`;
    });
    document.getElementById('seqList').innerHTML = h;
    document.getElementById('stepCount').innerText = sequence.length;
    document.getElementById('btnPlay').disabled = sequence.length === 0;
}

document.getElementById('btnPlay').onclick = async () => {
    if (isPlayingSequence) { isPlayingSequence = false; return; }
    if (sequence.length === 0) return;

    // Allow if motors are ON OR if it's a Soft Stop (Timeout)
    // Only block if explicitly stopped manually
    if (!motorsOn && explicitStop) {
        log("MOTORS STOPPED. Press 'ON' first.");
        return;
    }

    // Auto-Wake if needed
    if (!motorsOn) {
        log("Auto-Wake for Sequence...");
        send("A");
        await new Promise(r => setTimeout(r, 500)); // Wait for wake
    }

    isPlayingSequence = true;
    for (let i = 0; i < sequence.length; i++) {
        if (!isPlayingSequence || !motorsOn) break;
        let el = document.getElementById('sq' + i); if (el) el.style.background = '#007acc';

        // Restore Speed and Motion Mode
        // Restore Speed and Motion Mode (Order: Mode FIRST, then Speed)
        let step = sequence[i];
        if (step.m !== undefined) {
            motionMode = step.m;
            document.getElementById('selMotionMode').value = motionMode;
            if (isConnected || isDebugMode) send("X" + motionMode);
        }
        if (step.f !== undefined) {
            let fVal = step.f;
            document.getElementById('sldSpeed').value = Math.round(fVal * 100);
            document.getElementById('valSpeed').innerText = Math.round(fVal * 100) + "%";
            if (isConnected || isDebugMode) send("F" + fVal.toFixed(2));
        }

        ghost = { ...sequence[i] }; updUI(); drawAll();
        await execMove(sequence[i]);
        if (el) el.style.background = '';
    }
    isPlayingSequence = false;
};

function calcAxisTime(distSteps, vMax, accel) {
    if (distSteps === 0) return 0;
    if (accel === 0) return 1;

    let val = parseFloat(document.getElementById('sldSpeed').value) || 100.0;
    let factor = val / 100.0;

    let vTarget = vMax * factor;
    let fullRampDist = (vTarget * vTarget) / accel;

    if (distSteps < fullRampDist) return 2 * Math.sqrt(distSteps / accel);
    else return (distSteps / vTarget) + (vTarget / accel);
}

// --- EXECUTE MOVE WITH PATH PLANNING ---
async function execMove(tgt) {
    if (!isConnected && !isDebugMode) return;
    if (explicitStop) { log("<span style='color:red'>MANUAL STOP ACTIVE. Press 'ON' to reset.</span>"); alert("STOP ACTIVE. Press ON."); return; }
    // Removed motorsOn check to allow Auto-Wake
    // if (!motorsOn) { log("<span style='color:red'>MOTORS ARE OFF. Press 'ON' to enable.</span>"); alert("MOTORS DISABLED. Press ON first."); return; }

    // --- INPUT VALIDATION ---
    const isValid = (n) => typeof n === 'number' && isFinite(n);
    if (!isValid(tgt.s) || !isValid(tgt.e) || !isValid(tgt.z) || !isValid(tgt.w)) {
        log("<span style='color:red'>ERROR: Invalid or Empty Coordinates.</span>");
        alert("Invalid Coordinates! Please check your inputs.");
        return;
    }


    // Obtener la ruta segura (Waypoints)
    let route = PathPlanner.getRoute(real, tgt);

    // Ejecutar cada tramo secuencialmente
    for (let idx = 0; idx < route.length; idx++) {
        if (explicitStop) {
            log("<span style='color:red'>Movement aborted by STOP.</span>");
            break;
        }

        let point = route[idx];
        let isLastWaypoint = (idx === route.length - 1);

        let dS_steps = Math.abs(point.s - real.s) * STEPS_PER_DEG;
        let dE_steps = Math.abs(point.e - real.e) * STEPS_PER_DEG;
        let dZ_steps = Math.abs(point.z - real.z) * STEPS_PER_MM;
        let dW_deg = Math.abs(point.w - real.w);
        let dC_pct = Math.abs(point.c - real.c);

        // Convert Physical Units to Steps/s for Time Calculation
        let vS_steps = velS * STEPS_PER_DEG; let aS_steps = accS * STEPS_PER_DEG;
        let vE_steps = velE * STEPS_PER_DEG; let aE_steps = accE * STEPS_PER_DEG;
        let vZ_steps = velZ * STEPS_PER_MM; let aZ_steps = accZ * STEPS_PER_MM;

        let timeS = calcAxisTime(dS_steps, vS_steps, aS_steps);
        let timeE = calcAxisTime(dE_steps, vE_steps, aE_steps);
        let timeZ = calcAxisTime(dZ_steps, vZ_steps, aZ_steps);
        let timeW = dW_deg / VEL_SERVO_W;
        let timeC = dC_pct / VEL_SERVO_C;

        let maxTimeSec = Math.max(timeS, timeE, timeZ, timeW, timeC);
        if (maxTimeSec < 0.1) maxTimeSec = 0.2;

        startAnim(point, {
            s: timeS * 1000, e: timeE * 1000, z: timeZ * 1000, w: timeW * 1000, c: timeC * 1000
        }, maxTimeSec * 1000);

        if (isConnected && !isDebugMode) await send(`S${point.s.toFixed(2)} E${point.e.toFixed(2)} Z${point.z} W${point.w} C${point.c}`);
        else if (isDebugMode) log(`DEBUG: Move to S${point.s.toFixed(1)} E${point.e.toFixed(1)} Z${point.z}`);

        // El retardo tgt.d se aplica ÚNICAMENTE en el waypoint final del paso
        let waitDelay = isLastWaypoint ? ((tgt.d || 0) * 1000) : 0;
        let totalWaitMs = (maxTimeSec * 1000) + 100 + waitDelay;

        // Esperar comprobando periódicamente si se pulsó STOP
        let waitStart = performance.now();
        while (performance.now() - waitStart < totalWaitMs) {
            if (explicitStop) break;
            await new Promise(r => setTimeout(r, 40));
        }
    }
}

function startAnim(t, timesMs, maxDurMs) {
    anim.start = performance.now(); anim.from = { ...real }; anim.to = { ...t };
    anim.times = timesMs; anim.maxDuration = maxDurMs; anim.active = true;
}

function loop(ts) {
    if (anim.active && (!isPolling || isDebugMode)) {
        let elapsed = ts - anim.start;
        let pS = (anim.times.s > 0) ? (elapsed / anim.times.s) : 1;
        let pE = (anim.times.e > 0) ? (elapsed / anim.times.e) : 1;
        let pZ = (anim.times.z > 0) ? (elapsed / anim.times.z) : 1;
        let pW = (anim.times.w > 0) ? (elapsed / anim.times.w) : 1;
        let pC = (anim.times.c > 0) ? (elapsed / anim.times.c) : 1;
        if (pS > 1) pS = 1; if (pE > 1) pE = 1; if (pZ > 1) pZ = 1; if (pW > 1) pW = 1; if (pC > 1) pC = 1;

        real.s = anim.from.s + (anim.to.s - anim.from.s) * pS;
        real.e = anim.from.e + (anim.to.e - anim.from.e) * pE;
        real.z = anim.from.z + (anim.to.z - anim.from.z) * pZ;
        real.w = anim.from.w + (anim.to.w - anim.from.w) * pW;
        real.c = anim.from.c + (anim.to.c - anim.from.c) * pC;

        drawAll();

        if (elapsed >= anim.maxDuration) {
            anim.active = false; real = { ...anim.to }; drawAll();
        }
    }
    requestAnimationFrame(loop);
}
requestAnimationFrame(loop);

document.getElementById('btnDebug').onclick = () => {
    isDebugMode = !isDebugMode;
    const btn = document.getElementById('btnDebug');
    const st = document.getElementById('status');
    if (isDebugMode) {
        btn.innerText = "DEBUG ON"; btn.style.background = "#8e44ad"; btn.style.border = "2px solid #fff";
        if (!isConnected) {
            st.innerText = "DEBUG MODE (SIMULATION)"; st.className = "status-txt st-warn";
            document.getElementById('btnEnable').disabled = false;
            document.getElementById('btnStop').disabled = false;
            document.getElementById('btnSaveEEPROM').disabled = false;
            document.getElementById('btnSync').disabled = false;
            document.getElementById('mon_velS').value = velS; document.getElementById('mon_velE').value = velE; document.getElementById('mon_velZ').value = velZ;
            document.getElementById('mon_accS').value = accS; document.getElementById('mon_accE').value = accE; document.getElementById('mon_accZ').value = accZ;
            log("Debug Mode ENABLED. Serial commands are simulated.");
        }
    } else {
        btn.innerText = "DEBUG OFF"; btn.style.background = ""; btn.style.border = "";
        if (!isConnected) {
            st.innerText = "DISCONNECTED"; st.className = "status-txt st-disc";
            document.getElementById('btnEnable').disabled = true; document.getElementById('btnStop').disabled = true;
            document.getElementById('btnSendMove').disabled = true; document.getElementById('btnSync').disabled = true;
            document.getElementById('btnSaveEEPROM').disabled = true;
            ['btnHome', 'btnPlay'].forEach(i => document.getElementById(i).disabled = true);
            log("Debug Mode DISABLED.");
        }
    }
};

let isDisconnecting = false;

async function handleDisconnect() {
    if (isDisconnecting) return;
    isDisconnecting = true;
    console.log("Handling Disconnect...");
    stopPolling();

    // 1. Cancelar y liberar reader
    if (reader) {
        try {
            await reader.cancel().catch(() => { });
        } catch (e) { }
        try {
            reader.releaseLock();
        } catch (e) { }
        reader = null;
    }

    // 2. Esperar a que el stream del lector se cierre
    if (readerStreamClosed) {
        try {
            await readerStreamClosed.catch(() => { });
        } catch (e) { }
        readerStreamClosed = null;
    }

    // 3. Cerrar y liberar writer
    if (writer) {
        try {
            await writer.close().catch(() => { });
        } catch (e) { }
        try {
            writer.releaseLock();
        } catch (e) { }
        writer = null;
    }

    // 4. Cerrar el puerto serie
    if (port) {
        try {
            await port.close().catch(() => { });
        } catch (e) { }
        port = null;
    }

    // Siempre resetear el estado de la UI
    isConnected = false;
    isDisconnecting = false;
    document.getElementById('status').innerText = "DISCONNECTED";
    document.getElementById('status').className = "status-txt st-disc";
    document.getElementById('btnConnect').style.display = 'inline-block';
    document.getElementById('btnDisconnect').style.display = 'none';
    setMotorState(false);
    document.getElementById('btnEnable').disabled = true;
    document.getElementById('btnStop').disabled = true;
    document.getElementById('btnSync').disabled = true;
    document.getElementById('btnSaveEEPROM').disabled = true;
    log("Disconnected from Serial Port.");
}

document.getElementById('btnDisconnect').onclick = handleDisconnect;

if (navigator.serial) {
    navigator.serial.addEventListener('disconnect', handleDisconnect);
}

// === CONNECT LOGIC FIX ===
// Waits 3 seconds for Arduino reset before sending handshake
document.getElementById('btnConnect').onclick = async () => {
    if (!navigator.serial) return alert("Web Serial API no disponible en este navegador. Usa Chrome o Edge.");
    try {
        port = await navigator.serial.requestPort();
        await port.open({ baudRate: 115200 });

        const enc = new TextEncoderStream();
        enc.readable.pipeTo(port.writable).catch(() => { });
        writer = enc.writable.getWriter();

        const dec = new TextDecoderStream();
        readerStreamClosed = port.readable.pipeTo(dec.writable);
        const r = dec.readable.getReader();
        reader = r;

        // Start Reading Loop
        (async () => {
            let serialBuffer = "";
            try {
                while (true) {
                    const { value, done } = await r.read();
                    if (done) {
                        try { r.releaseLock(); } catch (e) { }
                        break;
                    }
                    serialBuffer += value;
                    let lines = serialBuffer.split('\n');
                    serialBuffer = lines.pop();
                    lines.forEach(l => {
                        l = l.trim(); if (!l) return;
                        if (l.includes("--- INICIO DEMO ---") || l.includes("--- INICIO ENDURANCE")) { startPolling(); log(">> " + l); }
                        else if (l.includes("--- FIN DEMO ---") || l.includes("--- FIN ---")) { stopPolling(); log(">> " + l); }
                        else if (l.includes("Soft Stop: Timeout.")) { explicitStop = false; log("Soft Stop (Auto-Wake Ready)"); }
                        else if (l.includes("Motores ACTIVADOS")) { setMotorState(true); log("Motors Enabled"); }
                        else if (l.includes("Motores DESACTIVADOS")) { setMotorState(false); log("Motors Disabled"); }
                        else if (l.startsWith("POS ->")) {
                            log("< " + l); // Log Position
                            let m = l.match(/S:\s*([-0-9.]+)\s+E:\s*([-0-9.]+)\s+Z:\s*([-0-9.]+)\s+W:\s*([-0-9.]+)\s+C:\s*([-0-9.]+)/);
                            if (m) {
                                real.s = parseFloat(m[1]); real.e = parseFloat(m[2]); real.z = parseFloat(m[3]); real.w = parseFloat(m[4]); real.c = parseFloat(m[5]);
                                document.getElementById('sldZ_Real').value = real.z; document.getElementById('valZ_Real').innerText = Math.round(real.z); drawAll();

                                if (isSyncing) {
                                    ghost = { ...real };
                                    updUI();
                                    drawAll();
                                    isSyncing = false;
                                    log("Synced Ghost to Real Position.");
                                }
                            }
                        }
                        else if (l.startsWith("VEL ->")) {
                            log("< " + l); // Log Velocity
                            let m = l.match(/S:\s*([-0-9.]+)\s+E:\s*([-0-9.]+)\s+Z:\s*([-0-9.]+)/);
                            if (m) {
                                velS = parseFloat(m[1]); velE = parseFloat(m[2]); velZ = parseFloat(m[3]);
                                // Update UI only if not focused
                                if (document.activeElement.id !== 'mon_velS') document.getElementById('mon_velS').value = velS;
                                if (document.activeElement.id !== 'mon_velE') document.getElementById('mon_velE').value = velE;
                                if (document.activeElement.id !== 'mon_velZ') document.getElementById('mon_velZ').value = velZ;
                            }
                        }
                        else if (l.startsWith("ACC ->")) {
                            log("< " + l); // Log Acceleration
                            let m = l.match(/S:\s*([-0-9.]+)\s+E:\s*([-0-9.]+)\s+Z:\s*([-0-9.]+)/);
                            if (m) {
                                accS = parseFloat(m[1]); accE = parseFloat(m[2]); accZ = parseFloat(m[3]);
                                // Update UI only if not focused
                                if (document.activeElement.id !== 'mon_accS') document.getElementById('mon_accS').value = accS;
                                if (document.activeElement.id !== 'mon_accE') document.getElementById('mon_accE').value = accE;
                                if (document.activeElement.id !== 'mon_accZ') document.getElementById('mon_accZ').value = accZ;
                            }
                        }
                        else if (l.startsWith("F:")) {
                            log("< " + l); // Log Speed Factor
                            let val = parseFloat(l.substring(2));
                            if (!isNaN(val)) {
                                let pct = Math.round(val * 100);
                                if (document.activeElement.id !== 'sldSpeed') {
                                    sldS.value = pct;
                                    document.getElementById('valSpeed').innerText = pct + "%";
                                }
                            }
                        }
                        else if (l.includes("Configuracion guardada (OK)")) { log("EEPROM Saved."); }
                        else if (l.includes("Homing OK")) { log("Homing Completed Successfully."); }
                        else if (l.includes("Iniciando Homing")) { log("Homing Started..."); }
                        else if (l.includes("Error: Falta Homing")) {
                            alert("Robot not Homed! Please press HOME (G) first.");
                            log("<span style='color:red'>ERROR: Homing Required. Press 'HOME'.</span>");
                        }
                        else log("< " + l);
                    });
                }
            } catch (err) {
                console.error("Read Loop Error:", err);
            } finally {
                handleDisconnect();
            }
        })();

        isConnected = true;
        document.getElementById('status').innerText = "CONNECTED (BOOTING...)"; document.getElementById('status').className = "status-txt st-warn";
        document.getElementById('btnConnect').style.display = 'none'; document.getElementById('btnDisconnect').style.display = 'inline-block';

        // LOGICA RETRASO 3 SEG
        log("Waiting 3s for Arduino Bootloader...");
        setTimeout(() => {
            try {
                if (!isConnected) return; // Abort if disconnected during wait
                document.getElementById('status').innerText = "CONNECTED (MOTORS OFF)";
                ['btnSync', 'btnStop', 'btnEnable', 'btnSaveEEPROM'].forEach(i => {
                    let el = document.getElementById(i);
                    if (el) el.disabled = false;
                });
                log("Ready. Sending P...");
                send("P"); // Force handshake
            } catch (err) { console.error(err); }
        }, 3000);

    } catch (e) { console.log(e); handleDisconnect(); }
};

// MODIFICADO: Ahora permite control inmediato si es debug
document.getElementById('btnEnable').onclick = () => {
    explicitStop = false; // Reset stop flag
    send("A");
    if (isDebugMode && !isConnected) {
        setMotorState(true);
        log("SIM: Motors Enabled");
    }
};

document.getElementById('btnStop').onclick = () => {
    explicitStop = true; // Set stop flag
    send("D");
    anim.active = false; isPlayingSequence = false; stopPolling();
    if (isDebugMode && !isConnected) {
        setMotorState(false);
        log("SIM: Motors Disabled");
    }
    if (isConnected) { setTimeout(async () => { await send("P"); setTimeout(() => { ghost = { ...real }; updUI(); drawAll(); log("State Synced. Waiting for ON..."); }, 200); }, 200); }
};

function setMotorState(state) {
    motorsOn = state; const st = document.getElementById('status');
    if (motorsOn) {
        st.innerText = isDebugMode && !isConnected ? "DEBUG (ON)" : "CONNECTED (ON)"; st.className = "status-txt st-conn";
        // Always enable if motors are on
        ['btnSendMove', 'btnHome', 'btnPlay'].forEach(i => document.getElementById(i).disabled = false);
    } else {
        st.innerText = isDebugMode && !isConnected ? "DEBUG (OFF)" : "CONNECTED (OFF)"; st.className = "status-txt st-warn";

        // If Manual Stop (explicitStop), DISABLE buttons.
        // If Soft Stop (Timeout) or just off but not stopped manually, ENABLE buttons (Auto-Wake).
        // FIX: Also disable if Disconnected and NOT in Debug Mode
        let disableButtons = explicitStop || (!isConnected && !isDebugMode);
        ['btnSendMove', 'btnHome', 'btnPlay'].forEach(i => document.getElementById(i).disabled = disableButtons);
    }
}

document.getElementById('btnSendMove').onclick = () => execMove(ghost);
document.getElementById('btnHome').onclick = () => { if (!motorsOn) return log("MOTORS OFF"); send("G"); ghost = { s: 0, e: 0, z: 100, w: 0, c: 0 }; startAnim(ghost, { s: 2000, e: 2000, z: 2000, w: 2000, c: 500 }, 2000); updUI(); };
document.getElementById('btnSync').onclick = () => {
    if (isDebugMode && !isConnected) {
        ghost = { ...real }; updUI(); drawAll(); log("SIM: Synced Ghost to Sim");
    } else {
        isSyncing = true;
        log("Sent: P (Sync)"); // Log the sync command
        send("P");
        // Timeout fallback in case P is lost
        setTimeout(() => { if (isSyncing) { isSyncing = false; log("Sync timed out."); } }, 2000);
    }
};
document.getElementById('btnSaveEEPROM').onclick = () => { if (isConnected || isDebugMode) send("K"); };
document.getElementById('btnSendCmd').onclick = () => { let v = document.getElementById('txtCmd').value; if (v) send(v); };

// Motion Mode Selector
document.getElementById('selMotionMode').addEventListener('change', (e) => {
    let mode = parseInt(e.target.value);
    motionMode = mode;
    send("X" + mode);
    // Enforce speed update after mode change to prevent firmware reset
    sendSpeed(true);
    console.log("Motion Mode Set:", mode);
});

// Call Init 3D
init3D();
resize();
updUI();
window.addEventListener('DOMContentLoaded', () => { resize(); updUI(); });
setTimeout(() => { resize(); updUI(); }, 150);
