// Drive the unitree-mujoco-web simulation worker through its existing protocol.
import { SceneView } from "/src/render/scene.ts";
import * as THREE from "/node_modules/three/build/three.module.js";

const view = new SceneView(document.getElementById("front"));
view.renderer.setPixelRatio(1);
view.camera.fov = 44;
view.camera.updateProjectionMatrix();

function marker(label, color, position) {
    const canvas = document.createElement("canvas");
    canvas.width = 256;
    canvas.height = 160;
    const ctx = canvas.getContext("2d");
    ctx.fillStyle = color;
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#191919";
    ctx.font = "bold 46px sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, 128, 80);
    const texture = new THREE.CanvasTexture(canvas);
    texture.colorSpace = THREE.SRGBColorSpace;
    const panel = new THREE.Mesh(
        new THREE.PlaneGeometry(0.64, 0.40),
        new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide }),
    );
    panel.position.set(...position);
    panel.up.set(0, 0, 1);
    panel.lookAt(0, 0, position[2]);
    view.scene.add(panel);
}

// These stationary signs are rendered in world coordinates for the search task.
marker("ORANGE", "#ed9950", [2.0, 3.0, 0.48]);
marker("BLUE", "#60b4d9", [3.2, -0.8, 0.48]);

const policy = "normal_walk/3_normal_walk";
const worker = new Worker("/src/worker/sim.worker.ts", { type: "module" });
let status = null;
let modelLoaded = false;
let frame = null;
let sample = null;
let failure = null;
let velocityDeadline = null;
const history = [];

function command(values) {
    worker.postMessage({ t: "command", cmd: values });
    velocityDeadline = values.some(value => value !== 0) ? performance.now() + 900 : null;
}

function fail(message) {
    failure = String(message);
    command([0, 0, 0]);
}

setInterval(() => {
    if (velocityDeadline !== null && performance.now() > velocityDeadline) command([0, 0, 0]);
}, 50);

const wrapped = angle => Math.atan2(Math.sin(angle), Math.cos(angle));

function receivePose(data) {
    // The upstream worker sends inspect immediately after the render frame
    // for that same physics tick. Do not pair it with a later render frame.
    if (!frame || !data.baseXY || !data.baseQuat || data.state !== "policy" || data.policy !== policy) return;
    const [x, y] = data.baseXY;
    if (frame.baseX !== x || frame.baseY !== y) return;
    const [w, qx, qy, qz] = data.baseQuat;
    const yaw = Math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
    const t = data.simT;
    if (![x, y, yaw, t, data.baseZ].every(Number.isFinite)) {
        fail("Non-finite AS2 simulator state");
        return;
    }
    if (data.baseZ < 0.20) {
        fail("The simulated AS2 has fallen");
        return;
    }
    if (history.length && t <= history.at(-1).t) history.length = 0;
    history.push({ x, y, yaw, t });
    while (history.length > 2 && t - history[1].t >= 0.22) history.shift();
    const first = history[0];
    const dt = t - first.t;
    if (dt < 0.15) return;
    const dx = (x - first.x) / dt, dy = (y - first.y) / dt;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const vx = c * dx + s * dy, vy = -s * dx + c * dy;
    const yaw_rate = wrapped(yaw - first.yaw) / dt;
    sample = {
        frame, quat: data.baseQuat, height: data.baseZ,
        receiptMono: performance.now(), received_at: Date.now() / 1000, simulation_time_s: t,
        base: { x, y, yaw, vx, vy, yaw_rate, stopped: Math.hypot(vx, vy) < 0.035 && Math.abs(yaw_rate) < 0.08 },
    };
}

worker.addEventListener("message", ({ data }) => {
    switch (data.t) {
        case "model":
            modelLoaded = data.desc.robot === "as2";
            if (modelLoaded) view.build(data.desc);
            frame = sample = null;
            history.length = 0;
            break;
        case "status":
            status = data;
            break;
        case "frame":
            frame = data;
            break;
        case "inspect":
            receivePose(data);
            break;
        case "error":
            fail(data.msg);
            break;
    }
});
worker.addEventListener("error", event => fail(event.message || "AS2 simulation worker failed"));

function current() {
    if (failure) throw new Error(failure);
    if (!modelLoaded || status?.robot !== "as2" || status.hoist !== false ||
        !sample || performance.now() - sample.receiptMono > 750) {
        throw new Error("No recent AS2 simulation frame");
    }
    return sample;
}

function measurement(value) {
    return { base: value.base, received_at: value.received_at, simulation_time_s: value.simulation_time_s };
}

window.as2Mujoco = {
    get failure() { return failure; },
    get ready() {
        return Boolean(sample && modelLoaded && status?.policy === policy && status?.hoist === false);
    },
    state() {
        return measurement(current());
    },
    velocity(values) {
        current();
        command(values);
    },
    stop() {
        command([0, 0, 0]);
        return sample?.simulation_time_s ?? null;
    },
    stoppedAfter(t) {
        return !failure && sample && sample.receiptMono + 750 >= performance.now() &&
            sample.simulation_time_s >= t + 0.55 && sample.base.stopped &&
            status?.command?.every(value => value === 0);
    },
    capture() {
        const value = current();
        view.sync(value.frame.xpos, value.frame.xmat);
        const [w, x, y, z] = value.quat;
        const heading = new THREE.Quaternion(x, y, z, w);
        const eye = new THREE.Vector3(0.34, 0, 0.10).applyQuaternion(heading)
            .add(new THREE.Vector3(value.base.x, value.base.y, value.height));
        const forward = new THREE.Vector3(1, 0, -0.045).applyQuaternion(heading);
        view.camera.position.copy(eye);
        view.camera.up.set(0, 0, 1).applyQuaternion(heading);
        view.camera.lookAt(eye.clone().add(forward));
        view.renderer.render(view.scene, view.camera);
        return { ...measurement(value), image: view.renderer.domElement.toDataURL("image/png") };
    },
};

try {
    const result = await fetch("./normal-walk.zip");
    if (!result.ok) throw new Error("Could not read the AS2 NORMAL_WALK policy pack");
    const zip = await result.arrayBuffer();
    worker.postMessage({ t: "init", robot: "as2", terrain: "flat" });
    worker.postMessage({ t: "inspect", on: true });
    worker.postMessage({ t: "importPack", zip }, [zip]);
    worker.postMessage({ t: "policy", name: policy });
    worker.postMessage({ t: "state", state: "policy" });
} catch (error) {
    fail(error);
}
