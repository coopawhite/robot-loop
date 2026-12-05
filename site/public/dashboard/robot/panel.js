// Read-only robot pose viewer; measured telemetry is separate from the GitHub snapshot.
import * as THREE from "./vendor/three.module.js";
import { OrbitControls } from "./vendor/OrbitControls.js";
import { loadModel } from "./model.js";
import { validSample, sampleStatus } from "./state.js";

const $ = id => document.getElementById(id);
const endpoint = "/api/robot-state";
const reference = [110, 15, -55, 0, -35, -70];
let sample = null;
let failure = "";
let mode = "live";
let model;
let renderer;
let lastTimestamp = -Infinity;
let displayed = [...reference];
let target = [...reference];
let frameTime = performance.now();
let previewStarted = 0;
let modelError = "";
let inView = true;

function status() {
  const state = mode === "preview" ? "preview" : failure ? "offline" : sampleStatus(sample);
  const labels = {
    waiting: "Waiting for telemetry", live: "Live · measured joints", stale: "Stale · last measured pose",
    offline: "Disconnected", "clock-error": "Timestamp ahead of clock", preview: "Preview · synthetic motion",
  };
  if ($("robot-status").dataset.state !== state) {
    $("robot-status").textContent = labels[state];
    $("robot-status").dataset.state = state;
  }
  const age = sample ? Math.max(0, (Date.now() - Date.parse(sample.captured_at)) / 1000) : null;
  $("robot-age").textContent = mode === "preview" ? "Illustrative motion · not a robot reading" :
    sample ? `Captured ${new Date(sample.captured_at).toLocaleTimeString()} · ${age.toFixed(1)}s ago` : "No measured pose received";
  $("robot-note").textContent = modelError || (mode === "preview" ?
    "Preview only. Return to live to see measured telemetry." :
    failure || (sample ? "Cup position is calculated from the cell model in FANUC WORLD." :
      "Reference pose only. Waiting for the arm laptop’s measured joint feed."));
  $("robot-overlay").textContent = mode === "preview" ? "SYNTHETIC PREVIEW" :
    !sample ? "REFERENCE POSE · NO TELEMETRY" : state === "live" ? "" : "LAST MEASURED POSE";
}

function readouts(joints) {
  joints.forEach((value, i) => { $(`robot-j${i + 1}`).textContent = value === null ? "—" : `${value.toFixed(1)}°`; });
  if (model && (sample || mode === "preview")) {
    const point = model.cupPosition();
    $("robot-cup").textContent = `X ${point.x.toFixed(1)} · Y ${point.y.toFixed(1)} · Z ${point.z.toFixed(1)} mm`;
  } else {
    $("robot-cup").textContent = "—";
  }
}

async function poll() {
  if (!document.hidden) {
    try {
      const response = await fetch(endpoint, { cache: "no-store", signal: AbortSignal.timeout(4000) });
      if (response.status === 204) {
        failure = sample ? "Telemetry feed is empty; showing the last measured pose." : "";
      } else {
        if (!response.ok) throw new Error("Telemetry feed unavailable; waiting for the arm laptop.");
        const next = await response.json();
        if (!validSample(next)) throw new Error("Invalid telemetry sample; keeping the last measured pose.");
        const timestamp = Date.parse(next.captured_at);
        if (timestamp > Date.now() + 1000) throw new Error("Telemetry clock is ahead; check the arm laptop’s clock.");
        if (timestamp < lastTimestamp) throw new Error("Out-of-order telemetry; keeping the last measured pose.");
        if (timestamp > lastTimestamp) {
          const first = sample === null;
          sample = next;
          lastTimestamp = timestamp;
          if (mode === "live") {
            target = [...sample.joints_deg];
            if (first) displayed = [...target];
          }
        }
        failure = "";
      }
    } catch (error) {
      failure = error.name === "TimeoutError" ? "Telemetry request timed out; showing the last measured pose." :
        error.message === "Failed to fetch" ? "Telemetry connection lost; showing the last measured pose." : error.message;
    }
  }
  status();
  setTimeout(poll, 1000);
}

$("robot-preview").addEventListener("click", () => {
  mode = mode === "live" ? "preview" : "live";
  previewStarted = performance.now();
  $("robot-preview").textContent = mode === "preview" ? "Return to live" : "Preview model";
  $("robot-preview").setAttribute("aria-pressed", String(mode === "preview"));
  target = [...(sample?.joints_deg || reference)];
  displayed = [...target];
  status();
});

async function init() {
  const viewport = $("robot-viewport");
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    viewport.prepend(renderer.domElement);
    renderer.domElement.setAttribute("aria-label", "3D FANUC robot. Drag to orbit; scroll or pinch to zoom.");
    renderer.domElement.setAttribute("role", "img");
    renderer.domElement.addEventListener("webglcontextlost", event => {
      event.preventDefault();
      modelError = "3D rendering paused. Reload the page to restore the view; joint readings remain available.";
      status();
    });
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 30);
    camera.up.set(0, 0, 1);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.minDistance = 0.4;
    controls.maxDistance = 5;
    controls.maxPolarAngle = Math.PI * 0.49;
    function reset() {
      camera.position.set(1.55, 1.8, 1.35);
      controls.target.set(-0.08, 0.22, 0.35);
      controls.update();
    }
    reset();
    $("robot-reset").addEventListener("click", reset);
    const light = new THREE.HemisphereLight(0xcce5ff, 0x414b52, 2.7);
    light.position.set(0, 0, 3);
    scene.add(light);
    const key = new THREE.DirectionalLight(0xffffff, 3);
    key.position.set(1, 2, 3);
    scene.add(key);
    const grid = new THREE.GridHelper(2.8, 28, 0x415d73, 0x233647);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.012;
    scene.add(grid);
    model = await loadModel(new URL("./model/cell.urdf", import.meta.url));
    scene.add(model.group);
    const axes = new THREE.AxesHelper(0.15);
    axes.position.z = 0.33;
    scene.add(axes);
    new ResizeObserver(() => {
      const { width, height } = viewport.getBoundingClientRect();
      if (!width || !height) return;
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
      renderer.setSize(width, height, false);
    }).observe(viewport);
    new IntersectionObserver(entries => { inView = entries[0].isIntersecting; }).observe(viewport);
    $("robot-viewport").dataset.ready = "true";
    function frame(now) {
      requestAnimationFrame(frame);
      const delta = Math.min((now - frameTime) / 1000, 0.1);
      frameTime = now;
      if (document.hidden || !inView) return;
      if (mode === "preview") {
        const t = (now - previewStarted) / 1000;
        displayed = [110 + 15 * Math.sin(t / 3), 15 + 6 * Math.sin(t / 4), -55 + 6 * Math.sin(t / 4), 0, -35, -70 + 10 * Math.sin(t / 3)];
      } else if (sampleStatus(sample) === "live" && !failure) {
        displayed = displayed.map((value, i) => THREE.MathUtils.lerp(value, target[i], 1 - Math.exp(-delta * 14)));
      } else {
        displayed = [...target];
      }
      model.setJoints(displayed);
      readouts(mode === "preview" ? displayed : sample?.joints_deg || Array(6).fill(null));
      controls.update();
      renderer.render(scene, camera);
    }
    requestAnimationFrame(frame);
  } catch {
    modelError = "3D view unavailable (WebGL or model loading failed). Measured joint readings remain available.";
    $("robot-viewport").dataset.ready = "error";
    status();
  }
}

setInterval(() => {
  status();
  if (!model || !inView) readouts(mode === "live" && sample ? sample.joints_deg : Array(6).fill(null));
}, 250);
init();
poll();
