import { connectBLE, disconnectBLE, sendCommand as writeBLECommand } from "./bluetooth.js";
"use strict";
const $ = id => document.getElementById(id);
const DEG = 180 / Math.PI;
const G = 9.80665;

/* ---------------- shared state ---------------- */
const att = { roll: 0, pitch: 0, yaw: 0, ready: false, lastT: null };  // radians, sensor frame rotated to car frame
const level = { roll: 0, pitch: 0 };
let gyroBias = [0, 0, 0];
let calibration = null;            // collects samples while calibrating
let accel = null;                  // latest acceleration in car frame
let linear = { x: 0, y: 0 };
const echoes = new Map();          // servo angle -> { distance, time }
let sweep = { angle: 90, distance: 0, seen: false };
let mirrored = false;
let lastPacket = 0;

/* ---------------- sensor cards ---------------- */
const limits = {};
function showSensor(name, value, digits) {
  if (typeof value !== "number") { $(name).textContent = "—"; return; }
  $(name).textContent = value.toFixed(digits);
  const l = limits[name] || (limits[name] = { min: value, max: value });
  l.min = Math.min(l.min, value);
  l.max = Math.max(l.max, value);
  $(name + "Range").textContent = `min ${l.min.toFixed(digits)} · max ${l.max.toFixed(digits)}`;
}

/* ---------------- orientation ---------------- */
// Car frame: X forward, Y left, Z up. The sensor must be mounted flat, Z up.
function toCarFrame(x, y, z) {
  const a = Number($("mount").value) / DEG;
  return [x * Math.cos(a) - y * Math.sin(a), x * Math.sin(a) + y * Math.cos(a), z];
}
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));

function updateOrientation(d) {
  const keys = ["ax", "ay", "az", "gx", "gy", "gz"];
  if (!keys.every(k => typeof d[k] === "number")) {
    accel = null; att.ready = false;
    return;
  }
  const [ax, ay, az] = toCarFrame(d.ax, d.ay, d.az);
  const raw = toCarFrame(d.gx, d.gy, d.gz);
  accel = { x: ax, y: ay, z: az };

  const accRoll = Math.atan2(ay, az);
  const accPitch = Math.atan2(-ax, Math.hypot(ay, az));

  // Use the car's own clock, because Bluetooth packets can arrive in bursts
  const t = typeof d.t === "number" ? d.t : performance.now();
  const dt = att.lastT === null ? 0 : (t - att.lastT) / 1000;
  att.lastT = t;

  if (calibration) {
    calibration.push({ gyro: raw, roll: accRoll, pitch: accPitch });
    if (calibration.length >= 40) finishCalibration();
  }

  if (!att.ready || dt <= 0 || dt > 0.5) {
    att.roll = accRoll;
    att.pitch = accPitch;
    att.ready = true;
  } else {
    const [p, q, r] = raw.map((v, i) => v - gyroBias[i]);
    const sr = Math.sin(att.roll), cr = Math.cos(att.roll);
    const cp = Math.max(Math.cos(att.pitch), 0.1);
    const tp = Math.sin(att.pitch) / cp;
    const rollRate = p + (sr * q + cr * r) * tp;
    const pitchRate = cr * q - sr * r;
    const yawRate = (sr * q + cr * r) / cp;

    att.roll = wrap(att.roll + rollRate * dt);
    att.pitch += pitchRate * dt;
    att.yaw = wrap(att.yaw + yawRate * dt);

    // Complementary filter: gently correct drift using gravity
    const size = Math.hypot(ax, ay, az) / G;
    if (size > 0.8 && size < 1.2) {
      const k = dt / (0.5 + dt);
      att.roll = wrap(att.roll + k * wrap(accRoll - att.roll));
      att.pitch += k * (accPitch - att.pitch);
    }
  }

  linear = {
    x: ax + G * Math.sin(att.pitch),
    y: ay - G * Math.cos(att.pitch) * Math.sin(att.roll)
  };
}

function startCalibration() {
  if (!accel) { setStatus("No MPU-6050 data to calibrate", "warn"); return; }
  calibration = [];
  $("zeroBtn").textContent = "Hold still…";
}
function finishCalibration() {
  const n = calibration.length;
  const mean = f => calibration.reduce((s, c) => s + f(c), 0) / n;
  const bias = [0, 1, 2].map(i => mean(c => c.gyro[i]));
  const moved = calibration.some(c => c.gyro.some((v, i) => Math.abs(v - bias[i]) > 0.1));
  if (!moved) {
    gyroBias = bias;
    level.roll = mean(c => c.roll);
    level.pitch = mean(c => c.pitch);
    att.yaw = 0;
  }
  calibration = null;
  $("zeroBtn").textContent = moved ? "Moved! Retry" : "Calibrate";
}
$("zeroBtn").onclick = startCalibration;
$("mount").onchange = () => {
  gyroBias = [0, 0, 0]; level.roll = level.pitch = 0;
  att.ready = false; att.yaw = 0;
};

// Angles as shown on screen (level offset removed)
function shownAngles() {
  return { roll: wrap(att.roll - level.roll), pitch: att.pitch - level.pitch, yaw: att.yaw };
}

function showAngles() {
  if (!att.ready) {
    for (const n of ["roll", "pitch", "yaw"]) { $(n).textContent = "—"; $(n + "Text").textContent = "no data"; }
    return;
  }
  const a = shownAngles();
  const show = (name, rad, positive, negative, flat) => {
    const deg = rad * DEG;
    $(name).textContent = Math.abs(deg).toFixed(1) + "°";
    $(name + "Text").textContent = Math.abs(deg) < 1.5 ? flat : deg > 0 ? positive : negative;
  };
  show("roll", a.roll, "right side down", "left side down", "level");
  show("pitch", -a.pitch, "nose up", "nose down", "level");
  show("yaw", a.yaw, "turned left", "turned right", "straight");
}

/* ---------------- acceleration meter ---------------- */
function fitCanvas(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight, s = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(w * s) || canvas.height !== Math.round(h * s)) {
    canvas.width = Math.round(w * s);
    canvas.height = Math.round(h * s);
  }
  const c = canvas.getContext("2d");
  c.setTransform(s, 0, 0, s, 0, 0);
  c.clearRect(0, 0, w, h);
  return { c, w, h };
}

const dot = { x: 0, y: 0 };
function drawAccel() {
  const { c, w, h } = fitCanvas($("gmeter"));
  const cx = w / 2, cy = h / 2, R = Math.max(10, Math.min(w, h) / 2 - 16);
  const full = 5;  // m/s² at the outer ring

  c.strokeStyle = "#555"; c.lineWidth = 1.5;
  for (const f of [1, 0.66, 0.33]) { c.beginPath(); c.arc(cx, cy, R * f, 0, 2 * Math.PI); c.stroke(); }
  c.beginPath(); c.moveTo(cx - R, cy); c.lineTo(cx + R, cy); c.moveTo(cx, cy - R); c.lineTo(cx, cy + R); c.stroke();
  c.fillStyle = "#999"; c.font = "11px monospace"; c.textAlign = "center"; c.textBaseline = "middle";
  c.fillText("FWD", cx, cy - R - 8);
  c.fillText("BACK", cx, cy + R + 9);

  let tx = 0, ty = 0, size = 0;
  if (accel) {
    size = Math.hypot(linear.x, linear.y);
    const k = Math.min(1, full / (size || 1));
    tx = -linear.y * k / full;   // car +Y is left, screen +X is right
    ty = -linear.x * k / full;
  }
  dot.x += (tx - dot.x) * 0.3;
  dot.y += (ty - dot.y) * 0.3;
  if (accel) {
    c.fillStyle = "#4fd1c5";
    c.beginPath(); c.arc(cx + dot.x * R, cy + dot.y * R, 7, 0, 2 * Math.PI); c.fill();
    c.fillStyle = "#eee"; c.textAlign = "left";
    c.fillText("motion " + size.toFixed(1), 2, h - 8);
  }

  for (const axis of ["x", "y", "z"]) {
    const v = accel ? accel[axis] : 0;
    $("a" + axis + "Text").textContent = accel ? v.toFixed(2) : "—";
    const pct = Math.min(Math.abs(v) / (2 * G), 1) * 50;
    const bar = $("a" + axis + "Bar");
    bar.style.width = pct + "%";
    bar.style.left = (v >= 0 ? 50 : 50 - pct) + "%";
  }
}

/* ---------------- radar ---------------- */
const FADE_MS = 6000;
$("flipBtn").onclick = e => { mirrored = !mirrored; e.target.classList.toggle("on", mirrored); };

function drawRadar() {
  const { c, w, h } = fitCanvas($("radar"));
  const cx = w / 2, cy = h - 18;
  const R = Math.max(10, Math.min(w / 2 - 34, cy - 24));
  const max = Number($("radarRange").value);
  const point = (deg, r) => {
    const a = (mirrored ? 180 - deg : deg) / DEG;
    return [cx + r * Math.cos(a), cy - r * Math.sin(a)];
  };
  const line = (deg, r) => { c.beginPath(); c.moveTo(cx, cy); c.lineTo(...point(deg, r)); c.stroke(); };

  c.strokeStyle = "#2f6b45"; c.lineWidth = 1;
  c.font = "11px monospace"; c.textBaseline = "middle"; c.textAlign = "center";
  for (let i = 1; i <= 4; i++) {
    c.beginPath(); c.arc(cx, cy, R * i / 4, Math.PI, 2 * Math.PI); c.stroke();
    c.fillStyle = "#7fae8d";
    c.fillText(max * i / 4, cx + R * i / 4, cy + 10);
  }
  for (let d = 0; d <= 180; d += 30) {
    line(d, R);
    const [x, y] = point(d, R + 15);
    if (d > 0 && d < 180) c.fillText(d + "°", x, y);
  }

  const now = performance.now();
  for (const [deg, e] of echoes) {
    const age = now - e.time;
    if (age > FADE_MS) { echoes.delete(deg); continue; }
    if (e.distance <= 0 || e.distance > max) continue;   // 0 means no echo
    const alpha = 1 - age / FADE_MS;
    const r = R * e.distance / max;
    c.strokeStyle = `rgba(255,92,92,${alpha * 0.35})`;
    c.lineWidth = 2;
    c.beginPath(); c.moveTo(...point(deg, r)); c.lineTo(...point(deg, R)); c.stroke();
    c.fillStyle = `rgba(255,92,92,${alpha})`;
    c.beginPath(); c.arc(...point(deg, r), 3.5, 0, 2 * Math.PI); c.fill();
  }

  if (sweep.seen) {
    c.strokeStyle = "#5ee07a"; c.lineWidth = 2.5;
    line(sweep.angle, R);
  }
}

/* ---------------- incoming data ---------------- */
function handleData(d) {
  lastPacket = performance.now();
  showSensor("temperature", d.temperature, 1);
  showSensor("humidity", d.humidity, 1);
  showSensor("pressure", d.pressure, 1);

  if (typeof d.angle === "number" && typeof d.distance === "number") {
    sweep = { angle: d.angle, distance: d.distance, seen: true };
    // Remove points from the previous sweep next to this angle
    for (const [k, e] of echoes)
      if (Math.abs(k - d.angle) <= 1 && lastPacket - e.time > 1000) echoes.delete(k);
    echoes.set(d.angle, { distance: d.distance, time: lastPacket });
    $("radarReadout").textContent =
      `angle ${d.angle}° · distance ${d.distance > 0 ? d.distance + " cm" : "no echo"}`;
  }
  updateOrientation(d);
}

function resetData() {
  att.ready = false; att.lastT = null; att.yaw = 0;
  accel = null; calibration = null; sweep.seen = false;
  gyroBias = [0, 0, 0]; level.roll = level.pitch = 0;
  echoes.clear(); lastPacket = 0;
  for (const n of ["temperature", "humidity", "pressure"]) {
    delete limits[n];
    $(n).textContent = "—";
    $(n + "Range").textContent = "min — · max —";
  }
  $("radarReadout").textContent = "angle — · distance —";
  $("zeroBtn").textContent = "Calibrate";
}

let link = false;
let busy = false;

function setStatus(text, kind = "") {
  $("status").textContent = text;
  $("status").className = kind;
}

const within = (promise, ms) =>
  Promise.race([promise.catch(() => { }), new Promise(r => setTimeout(r, ms))]);

function handleDisconnect(reason = "Disconnected") {
  link = false;
  writing = false;
  releaseAll();
  setLights(false);
  $("connectBtn").textContent = "Connect Bluetooth";
  setStatus(reason);
  updateCommand();
}

async function connect() {
  if (!("bluetooth" in navigator)) {
    setStatus("This browser has no Web Bluetooth. Use Chrome or Edge.", "warn");
    return;
  }
  stopDemo();
  busy = true;
  setStatus("Connecting…", "warn");
  try {
    await connectBLE({
      onData: handleData,
      onDisconnect: () => handleDisconnect("Connection lost")
    });
    resetData();
    writing = false;
    sentHorn = sentLights = null;
    link = true;
    $("connectBtn").textContent = "Disconnect";
    setStatus("Connected, waiting for data…", "warn");
    releaseAll();
  } catch (err) {
    link = false;
    setStatus(err.name === "NotFoundError" ? "No Bluetooth device selected" : "Could not connect: " + err.message, "warn");
  } finally {
    busy = false;
  }
}

async function disconnect(reason = "Disconnected") {
  if (!link) return;
  busy = true;
  releaseAll();
  setLights(false);
  link = false;
  await within((async () => {
    await writeBLECommand("S");
    await writeBLECommand("h");
    await writeBLECommand("o");
  })(), 300);
  disconnectBLE();
  handleDisconnect(reason);
  busy = false;
}

$("connectBtn").onclick = e => {
  e.target.blur();
  if (busy) return;
  link ? disconnect() : connect();
};

/* ---------------- driving, horn and lights ---------------- */
const NAMES = { F: "Forward", B: "Backward", L: "Turning left", R: "Turning right", S: "Stopped" };
const KEYS = { KeyW: "F", KeyA: "L", KeyS: "B", KeyD: "R", ArrowUp: "F", ArrowLeft: "L", ArrowDown: "B", ArrowRight: "R" };
const held = new Map();   // input source -> command; the newest one wins
let command = "S";
let writing = false;

const hornHeld = new Set();   // input sources currently holding the horn
let lightsOn = false;
let sentHorn = null, sentLights = null;   // last state sent to the car

// Protocol: F B L R S = drive, H/h = horn on/off, O/o = lights on/off
async function sendCommand() {
  if (!link || writing) return;
  writing = true;
  const sent = command, horn = hornHeld.size > 0, lights = lightsOn;
  try {
    await writeBLECommand(sent);
    if (horn !== sentHorn) {
      await writeBLECommand(horn ? "H" : "h");
      sentHorn = horn;
    }
    if (lights !== sentLights) {
      await writeBLECommand(lights ? "O" : "o");
      sentLights = lights;
    }
  } catch {
    // Disconnection listener handles dropped links
  } finally {
    writing = false;
  }
  if (link && (sent !== command || horn !== (hornHeld.size > 0) || lights !== lightsOn)) {
    sendCommand();
  }
}

function showAux(id, on) {
  $(id).classList.toggle("active", on);
  $(id).setAttribute("aria-pressed", on);
}

function updateCommand() {
  const next = [...held.values()].pop() || "S";
  const horn = hornHeld.size > 0;
  document.querySelectorAll(".key").forEach(k =>
    k.classList.toggle("pressed", [...held.values()].includes(k.dataset.cmd)));
  showAux("Buzzer", horn);
  showAux("LED", lightsOn);
  const parts = [NAMES[next]];
  if (horn) parts.push("Horn");
  if (lightsOn) parts.push("Lights on");
  const active = next !== "S" || horn || lightsOn;
  $("driveState").textContent = parts.join(" · ") + (!link && active ? " (car not connected)" : "");
  command = next;
  sendCommand();
}

function press(source, cmd) { held.delete(source); held.set(source, cmd); updateCommand(); }
function release(source) { held.delete(source); updateCommand(); }
function pressHorn(source) { hornHeld.add(source); updateCommand(); }
function releaseHorn(source) { hornHeld.delete(source); updateCommand(); }
function setLights(on) { lightsOn = on; updateCommand(); }
// Releases everything that is held down. Lights are a switch, so they stay as they are.
function releaseAll() { held.clear(); hornHeld.clear(); updateCommand(); }

// Repeat the command; the car stops by itself if these stop arriving
setInterval(sendCommand, 100);

addEventListener("keydown", e => {
  if (e.code === "Space") { e.preventDefault(); releaseAll(); return; }
  const onKey = e.target.closest && e.target.closest(".key");
  if (onKey && e.code === "Enter") { e.preventDefault(); press("enter", onKey.dataset.cmd); return; }
  const onHorn = e.target.closest && e.target.closest("#Buzzer");
  if (onHorn && e.code === "Enter") { e.preventDefault(); pressHorn("Enter"); return; }
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code === "KeyQ") {
    e.preventDefault();
    if (!e.repeat) pressHorn("KeyQ");
    return;
  }
  if (e.code === "KeyE") {
    e.preventDefault();
    if (!e.repeat) setLights(!lightsOn);
    return;
  }
  if (!KEYS[e.code]) return;
  e.preventDefault();
  if (!e.repeat) press(e.code, KEYS[e.code]);
});
addEventListener("keyup", e => {
  release(e.code === "Enter" ? "enter" : e.code);
  releaseHorn(e.code);
});
addEventListener("blur", releaseAll);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });

document.querySelectorAll(".key").forEach(key => {
  key.addEventListener("pointerdown", e => {
    e.preventDefault();
    key.setPointerCapture(e.pointerId);
    press("pointer" + e.pointerId, key.dataset.cmd);
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture"])
    key.addEventListener(type, e => release("pointer" + e.pointerId));
  key.addEventListener("contextmenu", e => e.preventDefault());
});

// Horn: sounds only while held
const hornBtn = $("Buzzer");
hornBtn.addEventListener("pointerdown", e => {
  if (e.button !== 0) return;
  e.preventDefault();
  hornBtn.setPointerCapture(e.pointerId);
  pressHorn("pointer" + e.pointerId);
});
for (const type of ["pointerup", "pointercancel", "lostpointercapture"])
  hornBtn.addEventListener(type, e => releaseHorn("pointer" + e.pointerId));
hornBtn.addEventListener("contextmenu", e => e.preventDefault());

// Lights: each press switches them on or off
$("LED").onclick = e => { e.currentTarget.blur(); setLights(!lightsOn); };

/* ---------------- demo mode ---------------- */
let demoTimer = null;
function stopDemo() {
  if (!demoTimer) return;
  clearInterval(demoTimer);
  demoTimer = null;
  $("demoBtn").classList.remove("on");
  resetData();
  setStatus("Not connected");
}
$("demoBtn").onclick = e => {
  e.target.blur();
  if (link || busy) return;
  if (demoTimer) { stopDemo(); return; }
  resetData();
  e.target.classList.add("on");
  let n = 0, angle = 15, dir = 1;
  demoTimer = setInterval(() => {
    const t = ++n * 0.05;
    const roll = 0.25 * Math.sin(t * 0.9), pitch = 0.18 * Math.sin(t * 0.6);
    const rollRate = 0.225 * Math.cos(t * 0.9), pitchRate = 0.108 * Math.cos(t * 0.6), yawRate = 0.35 * Math.cos(t * 0.4);
    angle += dir * 2;
    if (angle >= 165 || angle <= 15) dir = -dir;
    const wall = angle > 50 && angle < 85 ? 70 + 8 * Math.sin(angle / 7) : angle > 112 && angle < 138 ? 135 : 0;
    handleData({
      t: n * 50, angle, distance: Math.round(wall),
      temperature: 27.4 + 0.4 * Math.sin(t / 5), humidity: 56 + 2 * Math.sin(t / 7), pressure: 1008.3 + 0.3 * Math.sin(t / 9),
      ax: -G * Math.sin(pitch) + 1.2 * Math.sin(t * 1.7),
      ay: G * Math.cos(pitch) * Math.sin(roll) + 0.8 * Math.cos(t * 1.3),
      az: G * Math.cos(pitch) * Math.cos(roll),
      gx: rollRate - yawRate * Math.sin(pitch),
      gy: pitchRate * Math.cos(roll) + yawRate * Math.cos(pitch) * Math.sin(roll),
      gz: yawRate * Math.cos(pitch) * Math.cos(roll) - pitchRate * Math.sin(roll)
    });
  }, 50);
};

/* ---------------- 3D gyro view ---------------- */
let view3d = null;
async function init3d() {
  let THREE;
  try {
    THREE = await import("https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js");
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(35, 1, 0.1, 100);

    scene.add(new THREE.HemisphereLight(0xffffff, 0x333344, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 1.5);
    sun.position.set(3, 6, 4);
    scene.add(sun);
    const grid = new THREE.GridHelper(8, 16, 0x666666, 0x333333);
    grid.position.y = -0.75;
    scene.add(grid);

    // Three.js frame: +X forward, +Y up, +Z right
    const car = new THREE.Group();
    scene.add(car);
    const add = (geometry, color, x, y, z, parent = car) => {
      const mesh = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, roughness: 0.6 }));
      mesh.position.set(x, y, z);
      parent.add(mesh);
      const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 35),
        new THREE.LineBasicMaterial({ color: 0x0a0a0a }));
      mesh.add(edges);
      return mesh;
    };
    const box = (x, y, z) => new THREE.BoxGeometry(x, y, z);
    add(box(2.2, 0.3, 1.15), 0x2f8f87, 0, 0, 0);                 // chassis
    add(box(0.9, 0.28, 0.8), 0x3a3f4b, -0.4, 0.29, 0);           // electronics deck
    add(box(0.08, 0.1, 0.22), 0xfff3a0, 1.13, 0.02, -0.36);      // headlights (front)
    add(box(0.08, 0.1, 0.22), 0xfff3a0, 1.13, 0.02, 0.36);
    add(box(0.08, 0.1, 0.9), 0xd63c3c, -1.13, 0.02, 0);          // tail light (back)
    const wheel = new THREE.CylinderGeometry(0.34, 0.34, 0.25, 24).rotateX(Math.PI / 2);
    for (const x of [-0.72, 0.72]) for (const z of [-0.74, 0.74]) {
      add(wheel, 0x1b1b1b, x, -0.1, z);
      add(new THREE.CylinderGeometry(0.13, 0.13, 0.27, 12).rotateX(Math.PI / 2), 0xbbbbbb, x, -0.1, z);
    }
    // Arrow on the roof pointing forward
    const shape = new THREE.Shape();
    [[0.5, 0], [0.1, 0.3], [0.1, 0.12], [-0.3, 0.12], [-0.3, -0.12], [0.1, -0.12], [0.1, -0.3]]
      .forEach(([x, y], i) => i ? shape.lineTo(x, y) : shape.moveTo(x, y));
    add(new THREE.ShapeGeometry(shape).rotateX(-Math.PI / 2), 0xffc857, 0.55, 0.165, 0);
    // Ultrasonic sensor that turns with the servo
    const head = new THREE.Group();
    head.position.set(0.85, 0.42, 0);
    car.add(head);
    add(box(0.12, 0.24, 0.5), 0x2255aa, 0, 0, 0, head);
    for (const z of [-0.13, 0.13])
      add(new THREE.CylinderGeometry(0.09, 0.09, 0.12, 16).rotateZ(Math.PI / 2), 0xcccccc, 0.1, 0, z, head);

    function label(text, color, position) {
      const canvas = document.createElement("canvas");
      canvas.width = canvas.height = 128;
      const c = canvas.getContext("2d");
      c.fillStyle = color; c.beginPath(); c.arc(64, 64, 50, 0, 2 * Math.PI); c.fill();
      c.fillStyle = "#101010"; c.font = "bold 70px monospace"; c.textAlign = "center"; c.textBaseline = "middle";
      c.fillText(text, 64, 68);
      const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(canvas), depthTest: false }));
      sprite.position.copy(position);
      sprite.scale.set(0.34, 0.34, 1);
      sprite.renderOrder = 2;
      car.add(sprite);
    }
    function axis(name, hex, direction, length) {
      const group = new THREE.Group();
      const material = new THREE.MeshBasicMaterial({ color: hex });
      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, length, 10), material);
      shaft.position.y = length / 2;
      const tip = new THREE.Mesh(new THREE.ConeGeometry(0.09, 0.24, 14), material);
      tip.position.y = length + 0.1;
      group.add(shaft, tip);
      group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
      group.position.y = 0.15;
      car.add(group);
      label(name, hex, direction.clone().multiplyScalar(length + 0.4).add(new THREE.Vector3(0, 0.15, 0)));
    }
    axis("X", "#ff5c5c", new THREE.Vector3(1, 0, 0), 1.65);   // forward
    axis("Y", "#5ee07a", new THREE.Vector3(0, 0, -1), 1.35);  // left
    axis("Z", "#5aa8ff", new THREE.Vector3(0, 1, 0), 1.15);   // up

    const views = {
      iso: [-3, 2.7, 5.2],
      back: [-6.2, 1.3, 0],
      side: [0, 0.9, 6.2],
      top: [-0.01, 9.5, 0]
    };
    const setView = name => {
      camera.position.set(...views[name]);
      camera.lookAt(0, 0.4, 0);
      document.querySelectorAll("[data-view]").forEach(b => b.classList.toggle("on", b.dataset.view === name));
    };
    document.querySelectorAll("[data-view]").forEach(b => b.onclick = () => { b.blur(); setView(b.dataset.view); });
    setView("iso");

    const holder = $("scene");
    holder.replaceChildren(renderer.domElement);
    const target = new THREE.Quaternion();
    const euler = new THREE.Euler();
    let width = 0, height = 0;

    view3d = () => {
      const w = holder.clientWidth, h = holder.clientHeight;
      if (!w || !h) return;
      if (w !== width || h !== height) {
        width = w; height = h;
        renderer.setSize(w, h, false);
        camera.aspect = w / h;
        // Widen the view on narrow panels so the whole car stays visible
        camera.zoom = Math.min(1.4, camera.aspect / 1.35);
        camera.updateProjectionMatrix();
      }
      const a = att.ready ? shownAngles() : { roll: 0, pitch: 0, yaw: 0 };
      // Car frame (Z up) to three.js frame (Y up), rotation order yaw, pitch, roll
      euler.set(a.roll, a.yaw, -a.pitch, "YZX");
      target.setFromEuler(euler);
      car.quaternion.slerp(target, 0.35);
      head.rotation.y = sweep.seen ? ((mirrored ? 180 - sweep.angle : sweep.angle) - 90) / DEG : 0;
      renderer.render(scene, camera);
    };
  } catch (err) {
    console.error(err);
    $("scene").textContent = "3D view unavailable. It needs an internet connection (to load three.js) and WebGL.";
  }
}

/* ---------------- main loop ---------------- */
function frame() {
  showAngles();
  drawAccel();
  drawRadar();
  if (view3d) view3d();
  requestAnimationFrame(frame);
}

setInterval(() => {
  if (demoTimer) { setStatus("DEMO DATA (simulated)", "warn"); return; }
  if (!link || !lastPacket) return;
  if (performance.now() - lastPacket > 1500) setStatus("Connected, but no data arriving", "warn");
  else setStatus("● Live data", "live");
}, 300);

init3d();
requestAnimationFrame(frame);