// ArduDrone QUAD - outdoor VR flight at the University of Debrecen Vehicle Research Center (Járműlabor).
// Step 0.0.02.1. Scene frame: three.js x = East, y = Up, z = -North (glTF export of the Blender ENU site model).
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { VRButton } from 'three/examples/jsm/webxr/VRButton.js';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { XRControllerModelFactory } from 'three/examples/jsm/webxr/XRControllerModelFactory.js';
import { Quad, MODES } from '../flight.js';

const $ = (id) => document.getElementById(id);
const D2R = Math.PI / 180, G = 9.81;
const LAT0 = 47.5567173, LON0 = 21.5889347, RE = 6378137.0;    // site origin (centre of the round roof opening)
const PAD = { e: 33.3, n: 29.2 };                                // drone pad = SITL home
const enu2v = (e, n, u, v = new THREE.Vector3()) => v.set(e, u, -n);
const v2ll = (v) => ({ lat: LAT0 + (-v.z / RE) / D2R, lon: LON0 + (v.x / (RE * Math.cos(LAT0 * D2R))) / D2R });
const T0 = performance.now();
const timing = {};

// ------------------------------------------------------------------ ArduDrone QUAD parameters (ArduDrone QUAD paper, V6 build, quote 576)
// mass 0.716 kg, T/W 7.2 -> 4 x 12.64 N; 6S 1300 mAh; k_current calibrated so that hover current ~7.0 A
// (the paper's endurance model: 8.9 min hover to 20 % SoC). Pi Zero 2 W + SiK + GPS + flow ~ 0.6 A.
const PARAMS = {
  name: 'ArduDrone QUAD (TBS Source One V6, Matek H743-SLIM V3, XING2 2207 1855KV, 6S 1300 mAh)',
  mass_kg: 0.716, motors: 4, max_thrust_n: 12.64, max_current_a: 40, cells: 6, capacity_mah: 1300,
  v_full: 25.2, v_empty: 19.8, extra_current_a: 0.6, k_current: 0.344, radius: 0.16,
  drag_scale: 0.32,   // fitted to the SITL lap: 1.29 N drag at 9.5-10 m/s cruise (0.70 kg, 10.5 deg tilt); 1.0 = indoor-lab default
};
const FENCE = { r: 300, alt: 120 };   // like ArduPilot FENCE_RADIUS / FENCE_ALT_MAX

// ------------------------------------------------------------------ renderer / scene
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance', preserveDrawingBuffer: /shot=1/.test(location.search) });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 0.9;
renderer.xr.enabled = true;
renderer.xr.setFoveation?.(1);
document.body.appendChild(renderer.domElement);
const vrBtn = VRButton.createButton(renderer, { optionalFeatures: ['local-floor', 'bounded-floor', 'hand-tracking'] });
document.body.appendChild(vrBtn);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x9cc4e8);
scene.fog = new THREE.Fog(0xb9d3ea, 250, 1400);
// sky dome with a simple vertical gradient (one draw call)
{
  const g = new THREE.SphereGeometry(1800, 24, 12);
  const m = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false, fog: false,
    uniforms: { top: { value: new THREE.Color(0x4f86c6) }, hor: { value: new THREE.Color(0xd8e6f2) } },
    vertexShader: 'varying vec3 p; void main(){ p = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.); }',
    fragmentShader: 'uniform vec3 top; uniform vec3 hor; varying vec3 p; void main(){ float h = clamp(normalize(p).y*1.6,0.,1.); gl_FragColor = vec4(mix(hor, top, h),1.); }',
  });
  const sky = new THREE.Mesh(g, m); sky.renderOrder = -1; sky.name = 'sky'; scene.add(sky);
}
scene.add(new THREE.HemisphereLight(0xdfeeff, 0x6b6450, 1.1));
const sun = new THREE.DirectionalLight(0xfff3dd, 1.8); sun.position.set(-60, 120, 80); scene.add(sun);

const camera = new THREE.PerspectiveCamera(70, innerWidth / innerHeight, 0.05, 4000);
const rig = new THREE.Group(); rig.name = 'rig'; rig.add(camera); scene.add(rig);
const orbit = new OrbitControls(camera, renderer.domElement); orbit.enabled = false;
addEventListener('resize', () => { camera.aspect = innerWidth / innerHeight; camera.updateProjectionMatrix(); renderer.setSize(innerWidth, innerHeight); });

// ------------------------------------------------------------------ assets
const loader = new GLTFLoader();
const load = (u) => new Promise((ok, err) => loader.load(u, ok, undefined, err));
let site, droneTpl, lap = null;
const obstacles = [];     // {mesh, box} for collision ray casts
const groundMeshes = [];  // everything you can land on
const drone = new THREE.Group(); drone.name = 'ArduDrone'; scene.add(drone);
const props = [];         // {obj, dir}
let droneBottom = 0;

async function loadAll() {
  const t = performance.now();
  const [g, d] = await Promise.all([load('assets/jarmulabor_site.glb'), load('assets/ardudrone_quad_v6_lod.glb')]);
  timing.glb_ms = Math.round(performance.now() - t);
  // collision uses the original per-object meshes (kept out of the scene); rendering uses one merged mesh per material
  site = g.scene; site.name = 'Jarmulabor site (collision)';
  site.updateMatrixWorld(true);
  const byMat = new Map();
  site.traverse((o) => {
    if (!o.isMesh) return;
    if (/glazing/i.test(o.material?.name || '')) { o.material.color.set(0x7f9db0); o.material.emissive.set(0x1c3042); o.material.roughness = 0.15; o.material.metalness = 0.0; }   // fake sky reflection on the curtain walls
    const box = new THREE.Box3().setFromObject(o); o.userData.box = box;
    const big = /Ground_farmland/.test(o.name);
    if (!big) groundMeshes.push(o);
    // obstacles: anything that sticks out of the ground and is near the site
    if (!big && box.max.y > 0.35 && box.min.x > -600 && box.max.x < 600) obstacles.push({ mesh: o, box });
    const geo = o.geometry.clone().applyMatrix4(o.matrixWorld);
    for (const k of Object.keys(geo.attributes)) if (!['position', 'normal', 'uv'].includes(k)) geo.deleteAttribute(k);
    const key = o.material.uuid;
    if (!byMat.has(key)) byMat.set(key, { mat: o.material, geos: [] });
    byMat.get(key).geos.push(geo);
  });
  const render = new THREE.Group(); render.name = 'Jarmulabor site';
  for (const { mat, geos } of byMat.values()) {
    const hasUv = geos.every((g) => g.attributes.uv); if (!hasUv) for (const g of geos) g.deleteAttribute('uv');
    const merged = mergeGeometries(geos.map((g) => (g.index ? g.toNonIndexed() : g)), false);
    if (!merged) continue;
    mat.side = THREE.DoubleSide;   // some extruded walls of the site model have inward winding: shade both sides
    const m = new THREE.Mesh(merged, mat); m.name = 'site_' + mat.name; m.matrixAutoUpdate = false; render.add(m);
  }
  scene.add(render); timing.site_render_meshes = render.children.length; timing.site_collision_meshes = groundMeshes.length;
  // the drone: body + 4 props (prop_M1..M4), nose = +Z
  droneTpl = d.scene;
  const box = new THREE.Box3().setFromObject(droneTpl); droneBottom = -box.min.y;
  droneTpl.position.y = droneBottom;                 // drone origin = skid contact point
  drone.add(droneTpl);
  const spin = { M1: 1, M2: 1, M3: -1, M4: -1 };    // M1/M2 CCW, M3/M4 CW seen from above
  droneTpl.traverse((o) => { const m = /^prop_(M[1-4])/.exec(o.name); if (m) props.push({ obj: o, dir: spin[m[1]] }); });
  try { lap = await (await fetch('assets/sitl_lap_enu.json')).json(); } catch (e) { console.warn('no SITL lap', e); }
  timing.ready_ms = Math.round(performance.now() - T0);
}

// ------------------------------------------------------------------ flight model with ray-cast collisions against the site
const ray = new THREE.Raycaster();
class OutdoorQuad extends Quad {
  collide(prev, world) {
    const r = this.p.radius;
    const impact = (n, what) => {
      const vn = -this.vel.dot(n);
      if (vn > 3.0 && this.armed) this.crash(`Impact ${vn.toFixed(1)} m/s (${what})`);
      if (vn > 0) this.vel.addScaledVector(n, vn * 1.25);
    };
    // 1) swept ray from the previous to the new position (buildings, trees, PV arrays, signs)
    const d = this.pos.clone().sub(prev); const len = d.length();
    if (len > 1e-6) {
      d.divideScalar(len);
      const near = world.nearObstacles(prev, len + r + 1);
      if (near.length) {
        ray.set(prev, d); ray.far = len + r;
        const hit = ray.intersectObjects(near, false)[0];
        if (hit && hit.face) {
          const n = hit.face.normal.clone().transformDirection(hit.object.matrixWorld);
          if (n.dot(d) > 0) n.negate();
          if (!(n.y > 0.7)) {       // walls / undersides; upward faces are handled as ground below
            this.pos.copy(hit.point).addScaledVector(d, -r).addScaledVector(n, 0.01);
            impact(n, hit.object.name.replace(/_\d+$/, ''));
          }
        }
      }
    }
    // 2) ground / roofs: cast down from just above the drone
    let ground = 0;
    const near = world.nearGround(this.pos);
    if (near.length) {
      ray.set(new THREE.Vector3(this.pos.x, Math.max(this.pos.y, prev.y) + 0.25, this.pos.z), new THREE.Vector3(0, -1, 0)); ray.far = 400;
      const hit = ray.intersectObjects(near, false)[0];
      if (hit) ground = Math.max(ground, hit.point.y);
    }
    // 3) geofence (soft wall)
    const h = Math.hypot(this.pos.x - world.home.x, this.pos.z - world.home.z);
    if (h > FENCE.r) { const k = FENCE.r / h; this.pos.x = world.home.x + (this.pos.x - world.home.x) * k; this.pos.z = world.home.z + (this.pos.z - world.home.z) * k; this.vel.x *= 0.3; this.vel.z *= 0.3; this.msg = 'Fence: 300 m radius'; }
    if (this.pos.y > FENCE.alt) { this.pos.y = FENCE.alt; if (this.vel.y > 0) this.vel.y = 0; this.msg = 'Fence: 120 m altitude'; }
    // 4) touch-down
    this.landed = false;
    if (this.pos.y <= ground) {
      const vd = -this.vel.y;
      if (vd > 3.5 && this.armed) this.crash('Hard landing ' + vd.toFixed(1) + ' m/s');
      this.pos.y = ground; if (this.vel.y < 0) this.vel.y = 0;
      this.vel.x *= 0.85; this.vel.z *= 0.85; this.landed = true;
      if (!this.armed || this.crashed) { this.pitch *= 0.8; this.roll *= 0.8; this.q.setFromEuler(new THREE.Euler(this.pitch, this.yaw, this.roll, 'YXZ')); }
    }
    this.groundY = ground;
  }
}
const quad = new OutdoorQuad(PARAMS);
const home = enu2v(PAD.e, PAD.n, 0);
const world = {
  home, floorY: 0,
  nearObstacles(p, rad) { const out = []; for (const o of obstacles) if (o.box.distanceToPoint(p) < rad) out.push(o.mesh); return out; },
  nearGround(p) { const out = []; for (const m of groundMeshes) { const b = m.userData.box; if (p.x >= b.min.x && p.x <= b.max.x && p.z >= b.min.z && p.z <= b.max.z) out.push(m); } return out; },
};

function resetDrone() {
  quad.reset(new THREE.Vector3(home.x, 0.12, home.z), Math.PI);   // nose north (-Z)
  quad.used_mah = 0; quad.t = 0; quad.maxAlt = 0; quad.maxSpeed = 0; quad.voltage = PARAMS.v_full;
  quad.mode = 'ALT_HOLD'; auto = null; track.length = 0; trackLine.geometry.setDrawRange(0, 0); log.length = 0; quad.collide(quad.pos.clone(), world);
}

// ------------------------------------------------------------------ track lines: SITL lap (orange) and the VR flight (cyan)
const MAXT = 30000;
const trackBuf = new Float32Array(MAXT * 3);
const trackGeom = new THREE.BufferGeometry(); trackGeom.setAttribute('position', new THREE.BufferAttribute(trackBuf, 3));
const trackLine = new THREE.Line(trackGeom, new THREE.LineBasicMaterial({ color: 0x22d3ee })); trackLine.frustumCulled = false; scene.add(trackLine);
const track = [];
let lapLine = null, ghost = null, ghostOn = false, ghostT = 0;
function buildLap() {
  if (!lap) return;
  const pts = lap.rows.filter((r) => r[8]).map((r) => enu2v(r[1], r[2], r[3]));
  lapLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineDashedMaterial({ color: 0xff8a00, dashSize: 0.8, gapSize: 0.4 }));
  lapLine.computeLineDistances(); lapLine.visible = false; scene.add(lapLine);
  ghost = droneTpl.clone(true);
  ghost.traverse((o) => { if (o.isMesh) { o.material = new THREE.MeshBasicMaterial({ color: 0xff8a00, transparent: true, opacity: 0.45, depthWrite: false }); } });
  ghost.visible = false; scene.add(ghost);
}
function lapSample(t) {   // linear interpolation of the SITL log at time t
  const R = lap.rows; let i = 1;
  while (i < R.length - 1 && R[i][0] < t) i++;
  const a = R[i - 1], b = R[i], f = THREE.MathUtils.clamp((t - a[0]) / Math.max(1e-6, b[0] - a[0]), 0, 1);
  const L = (k) => a[k] + (b[k] - a[k]) * f;
  let dy = b[4] - a[4]; if (dy > Math.PI) dy -= 2 * Math.PI; if (dy < -Math.PI) dy += 2 * Math.PI;
  return { e: L(1), n: L(2), u: L(3), yaw: a[4] + dy * f, roll: L(5), pitch: L(6), mode: a[7], armed: a[8] };
}
function placeFromNED(obj, s) {   // ArduPilot attitude (NED: yaw from north, clockwise) -> three.js
  enu2v(s.e, s.n, Math.max(0, s.u), obj.position);
  obj.quaternion.setFromEuler(new THREE.Euler(-s.pitch, Math.PI - s.yaw, s.roll, 'YXZ'));   // NED pitch up = nose up = backwards here
}

// ------------------------------------------------------------------ autopilot: fly the SITL lap with the VR flight model (time-parameterised)
const AP = { kp: 2.0, kd: 2.8, tilt: 30 };   // lap-follower gains
let auto = null;
function startAuto() {
  if (!lap) return;
  resetDrone(); ghostOn = true; ghostT = 0; lapLine.visible = true;
  const air = lap.rows.filter((r) => r[8]);
  auto = { t: air[0][0], t1: air[air.length - 1][0], err: [], errH: [], errV: [], series: [], acc: 0 };
  quad.mode = 'ALT_HOLD'; quad.arm(0); quad.altTarget = quad.pos.y;
  ghostT = auto.t;
}
function autoSticks(dt) {
  const s = lapSample(auto.t), sa = lapSample(auto.t - 0.25), sb = lapSample(auto.t + 0.25);
  const tgt = enu2v(s.e, s.n, s.u), pa = enu2v(sa.e, sa.n, sa.u), pb = enu2v(sb.e, sb.n, sb.u);
  const vff = pb.clone().sub(pa).multiplyScalar(2);                              // feed-forward velocity (central difference)
  const aff = pb.clone().add(pa).addScaledVector(tgt, -2).multiplyScalar(16);    // feed-forward acceleration
  const ep = tgt.clone().sub(quad.pos); const ev = vff.clone().sub(quad.vel);
  const a = new THREE.Vector3(AP.kp * ep.x + AP.kd * ev.x + aff.x, 0, AP.kp * ep.z + AP.kd * ev.z + aff.z);
  const y = quad.yaw, f = new THREE.Vector3(Math.sin(y), 0, Math.cos(y)), rgt = new THREE.Vector3(-Math.cos(y), 0, Math.sin(y));
  const lim = AP.tilt * D2R, amax = 35 * D2R;
  const st = { pitch: THREE.MathUtils.clamp(Math.atan(a.dot(f) / G), -lim, lim) / amax, roll: THREE.MathUtils.clamp(Math.atan(a.dot(rgt) / G), -lim, lim) / amax };
  // yaw: follow the logged heading
  const yawDes = Math.PI - s.yaw; let e = yawDes - quad.yaw; e = Math.atan2(Math.sin(e), Math.cos(e));
  st.yaw = THREE.MathUtils.clamp(-e * 2.0 / (200 * D2R), -1, 1);
  // height: ALT_HOLD climb-rate stick (2.5 m/s full scale)
  const climb = (tgt.y - quad.pos.y) * 1.2 + vff.y;
  st.thr = THREE.MathUtils.clamp(climb / 2.5, -1, 1);
  if (s.mode === 'LAND' && quad.landed) { st.thr = -1; }
  // tracking error vs the SITL position at the same time stamp
  const dh = Math.hypot(ep.x, ep.z), dv = Math.abs(ep.y);
  auto.err.push(Math.hypot(dh, dv)); auto.errH.push(dh); auto.errV.push(dv);
  auto.acc += dt; if (auto.acc >= 0.1) { auto.acc -= 0.1; auto.series.push([+auto.t.toFixed(2), +tgt.x.toFixed(3), +(-tgt.z).toFixed(3), +tgt.y.toFixed(3), +quad.pos.x.toFixed(3), +(-quad.pos.z).toFixed(3), +quad.pos.y.toFixed(3), +quad.current.toFixed(2), +quad.throttle.toFixed(3), +quad.vel.length().toFixed(2)]); }
  auto.t += dt;
  if (auto.t >= auto.t1) { finishAuto(); }
  return st;
}
let lastAuto = null;
function finishAuto() {
  const rms = (a) => Math.sqrt(a.reduce((s, x) => s + x * x, 0) / Math.max(1, a.length));
  lastAuto = { samples: auto.err.length, rms_3d_m: +rms(auto.err).toFixed(3), rms_h_m: +rms(auto.errH).toFixed(3), rms_v_m: +rms(auto.errV).toFixed(3),
    max_3d_m: +Math.max(...auto.err).toFixed(3), duration_s: +(auto.t1 - lap.rows.find((r) => r[8])[0]).toFixed(1),
    used_mah: +quad.used_mah.toFixed(1), crashed: quad.crashed, path_m: +pathLength().toFixed(1),
    series_fields: ['t', 'sitl_e', 'sitl_n', 'sitl_u', 'vr_e', 'vr_n', 'vr_u', 'current_a', 'throttle', 'speed_ms'], series: auto.series };
  auto = null; if (quad.armed && quad.landed) quad.arm(0);
  quad.msg = `AUTO lap done: RMS ${lastAuto.rms_3d_m} m vs SITL`;
}
function pathLength() { let L = 0; for (let i = 1; i < track.length; i++) L += track[i].distanceTo(track[i - 1]); return L; }

// ------------------------------------------------------------------ inputs: keyboard, gamepad / RC (USB), VR controllers (mode 2)
const keys = {};
addEventListener('keydown', (e) => {
  keys[e.code] = true;
  if (e.repeat) return;
  if (e.code === 'Space') { quad.arm(sticks.thr); e.preventDefault(); }
  if (e.code === 'KeyM') cycleMode();
  if (e.code === 'KeyR') resetDrone();
  if (e.code === 'KeyC') cycleCam();
  if (e.code === 'KeyG') toggleGhost();
  if (e.code === 'KeyP') startAuto();
  if (e.code === 'KeyL') downloadLog();
  if (e.code === 'KeyH') $('help').classList.toggle('hide');
});
addEventListener('keyup', (e) => { keys[e.code] = false; });
const sticks = { thr: 0, yaw: 0, pitch: 0, roll: 0 };
let manThr = 0;
const xrBtnPrev = {};
function cycleMode() { const i = (MODES.indexOf(quad.mode) + 1) % MODES.length; quad.mode = MODES[i]; if (quad.mode === 'ALT_HOLD') quad.altTarget = quad.pos.y; else manThr = quad.throttle; }
function toggleGhost() { if (!lap) return; ghostOn = !ghostOn; lapLine.visible = ghostOn; ghostT = lap.rows.find((r) => r[8])[0]; }
function readSticks(dt) {
  if (auto) return autoSticks(dt);
  const k = (a, b) => (keys[a] ? 1 : 0) - (keys[b] ? 1 : 0);
  const s = { thr: 0, yaw: k('KeyD', 'KeyA'), pitch: k('ArrowUp', 'ArrowDown'), roll: k('ArrowRight', 'ArrowLeft') };
  if (quad.mode === 'ALT_HOLD') s.thr = k('KeyW', 'KeyS');
  else { manThr = THREE.MathUtils.clamp(manThr + k('KeyW', 'KeyS') * dt * 0.6, 0, 1); s.thr = manThr; }
  // gamepads (also RC transmitters in USB joystick mode, e.g. RadioMaster Pocket)
  for (const gp of navigator.getGamepads?.() || []) {
    if (!gp || gp.axes.length < 4 || /xr|oculus|meta/i.test(gp.id)) continue;
    const dz = (v) => (Math.abs(v) < 0.06 ? 0 : v);
    s.yaw += dz(gp.axes[0]); s.roll += dz(gp.axes[2]); s.pitch += -dz(gp.axes[3]);
    const t = -dz(gp.axes[1]);
    if (quad.mode === 'ALT_HOLD') s.thr += t; else if (t !== 0) s.thr = (t + 1) / 2;
    if (gp.buttons[0]?.pressed && !xrBtnPrev['gp0']) quad.arm(s.thr); xrBtnPrev['gp0'] = gp.buttons[0]?.pressed;
  }
  // VR controllers: left stick throttle/yaw, right stick pitch/roll, A arm, B mode, X view, Y reset, left trigger ghost
  const ses = renderer.xr.getSession();
  if (ses) for (const src of ses.inputSources) {
    const gp = src.gamepad; if (!gp) continue;
    const ax = gp.axes.length >= 4 ? [gp.axes[2], gp.axes[3]] : [gp.axes[0], gp.axes[1]];
    const dz = (v) => (Math.abs(v) < 0.08 ? 0 : v);
    const press = (i, key, fn) => { const p = !!gp.buttons[i]?.pressed; if (p && !xrBtnPrev[key]) fn(); xrBtnPrev[key] = p; };
    if (src.handedness === 'left') {
      s.yaw += dz(ax[0]);
      const t = -dz(ax[1]);
      if (quad.mode === 'ALT_HOLD') s.thr += t; else { manThr = THREE.MathUtils.clamp(manThr + t * dt * 0.8, 0, 1); s.thr = manThr; }
      press(4, 'X', cycleCam); press(5, 'Y', resetDrone); press(0, 'LT', toggleGhost);
    } else if (src.handedness === 'right') {
      s.roll += dz(ax[0]); s.pitch += -dz(ax[1]);
      press(4, 'A', () => quad.arm(s.thr)); press(5, 'B', cycleMode); press(0, 'RT', startAuto);
    }
  }
  for (const key of ['yaw', 'pitch', 'roll']) s[key] = THREE.MathUtils.clamp(s[key], -1, 1);
  s.thr = THREE.MathUtils.clamp(s.thr, quad.mode === 'ALT_HOLD' ? -1 : 0, 1);
  return s;
}

// ------------------------------------------------------------------ live telemetry (optional): ?ws=ws://localhost:8765 from tools/mav_ws_bridge.py
let live = null;
const wsUrl = new URLSearchParams(location.search).get('ws');
if (wsUrl) {
  live = { obj: null, last: 0, n: 0, msg: 'connecting' };
  const connect = () => {
    const ws = new WebSocket(wsUrl);
    ws.onopen = () => { live.msg = 'connected'; };
    ws.onclose = () => { live.msg = 'disconnected, retrying'; setTimeout(connect, 2000); };
    ws.onmessage = (ev) => { try { const d = JSON.parse(ev.data); live.d = d; live.last = performance.now(); live.n++; } catch (e) { /* ignore */ } };
  };
  connect();
}
function updateLive() {
  if (!live || !live.d || !droneTpl) return;
  if (!live.obj) {
    live.obj = droneTpl.clone(true);
    live.obj.traverse((o) => { if (o.isMesh) o.material = new THREE.MeshStandardMaterial({ color: 0x34d399, emissive: 0x0b3b2a, transparent: true, opacity: 0.8 }); });
    scene.add(live.obj);
  }
  const d = live.d;
  const n = (d.lat - LAT0) * D2R * RE, e = (d.lon - LON0) * D2R * RE * Math.cos(LAT0 * D2R);
  placeFromNED(live.obj, { e, n, u: d.alt ?? 0, yaw: d.yaw ?? 0, roll: d.roll ?? 0, pitch: d.pitch ?? 0 });
}

// ------------------------------------------------------------------ cameras
const CAMS = ['Chase', 'FPV', 'Pilot (line of sight)', 'Top', 'Free orbit'];
let camMode = 0;
function cycleCam() { camMode = (camMode + 1) % CAMS.length; orbit.enabled = CAMS[camMode] === 'Free orbit' && !renderer.xr.isPresenting; if (orbit.enabled) { orbit.target.copy(drone.position); } if (renderer.xr.isPresenting) placeVR(); }
const pilotSpot = enu2v(PAD.e - 2, PAD.n - 7, 0);    // standing 7 m south of the pad, like a real line-of-sight pilot
const camTmp = new THREE.Vector3();
function updateCamera(dt) {
  if (camMode < 0) return;   // camera driven by a script (screenshots)
  if (renderer.xr.isPresenting) { if (CAMS[camMode] === 'Chase' || CAMS[camMode] === 'FPV') placeVR(dt); return; }
  rig.position.set(0, 0, 0); rig.quaternion.identity();
  const fwd = new THREE.Vector3(Math.sin(quad.yaw), 0, Math.cos(quad.yaw));
  const c = CAMS[camMode];
  if (c === 'Chase') {
    camTmp.copy(drone.position).addScaledVector(fwd, -3.2); camTmp.y += 1.3;
    camera.position.lerp(camTmp, Math.min(1, dt * 4)); camera.lookAt(drone.position.x, drone.position.y + 0.2, drone.position.z);
  } else if (c === 'FPV') {
    camera.position.copy(drone.position).add(new THREE.Vector3(0, 0.07, 0.14).applyQuaternion(drone.quaternion));   // in front of the stack, like the FPV camera slot
    camera.quaternion.copy(drone.quaternion).multiply(new THREE.Quaternion().setFromEuler(new THREE.Euler(-20 * D2R, Math.PI, 0)));
  } else if (c === 'Pilot (line of sight)') {
    camera.position.set(pilotSpot.x, 1.7, pilotSpot.z); camera.lookAt(drone.position);
  } else if (c === 'Top') {
    camera.position.set(drone.position.x, drone.position.y + 45, drone.position.z + 0.01); camera.lookAt(drone.position);
  } else { orbit.target.lerp(drone.position, Math.min(1, dt * 3)); orbit.update(); }
}
function placeVR(dt = 1) {
  // VR: move the rig (never the camera). Pilot = stand next to the pad; Chase = float behind the drone; Top = on the roof edge.
  const c = CAMS[camMode];
  if (c === 'Chase' || c === 'FPV') {
    const fwd = new THREE.Vector3(Math.sin(quad.yaw), 0, Math.cos(quad.yaw));
    camTmp.copy(drone.position).addScaledVector(fwd, -3.5); camTmp.y = Math.max(0, drone.position.y - 1.2);
    rig.position.lerp(camTmp, Math.min(1, dt * 2));
    rig.rotation.set(0, quad.yaw + Math.PI, 0);
  } else if (c === 'Top') { rig.position.set(home.x - 6, 10.6, home.z + 6); rig.rotation.set(0, Math.PI * 0.75, 0); }
  else { rig.position.set(pilotSpot.x, 0, pilotSpot.z); rig.rotation.set(0, Math.PI, 0); }
}
renderer.xr.addEventListener('sessionstart', () => { camMode = 2; placeVR(); });
renderer.xr.addEventListener('sessionend', () => { rig.position.set(0, 0, 0); rig.rotation.set(0, 0, 0); camMode = 0; });

// ------------------------------------------------------------------ VR controllers + wrist HUD
const cmf = new XRControllerModelFactory();
for (let i = 0; i < 2; i++) { const g = renderer.xr.getControllerGrip(i); g.add(cmf.createControllerModel(g)); rig.add(g); }
const hudCanvas = document.createElement('canvas'); hudCanvas.width = 640; hudCanvas.height = 400;
const hudTex = new THREE.CanvasTexture(hudCanvas); hudTex.colorSpace = THREE.SRGBColorSpace;
const hudMesh = new THREE.Mesh(new THREE.PlaneGeometry(0.24, 0.15), new THREE.MeshBasicMaterial({ map: hudTex, transparent: true, toneMapped: false }));
hudMesh.position.set(0, 0.07, -0.05); hudMesh.rotation.x = -0.9; hudMesh.visible = false;
renderer.xr.getControllerGrip(0).add(hudMesh);
function drawVRHud(lines) {
  const c = hudCanvas.getContext('2d');
  c.fillStyle = 'rgba(12,18,28,0.88)'; c.fillRect(0, 0, 640, 400);
  c.fillStyle = '#7dd3fc'; c.font = '600 30px Arial'; c.fillText('ArduDrone QUAD - Vehicle Research Center', 18, 40);
  c.font = '26px Arial';
  lines.forEach((l, i) => { c.fillStyle = l.startsWith('!') ? '#fca5a5' : '#e5e7eb'; c.fillText(l.replace(/^!/, ''), 18, 82 + i * 34); });
  hudTex.needsUpdate = true;
}

// ------------------------------------------------------------------ logger (10 Hz) -> CSV
const log = [];
let logAcc = 0;
function logRow() {
  const ll = v2ll(quad.pos);
  log.push([quad.t.toFixed(2), quad.mode, quad.armed ? 1 : 0, (quad.pos.x).toFixed(3), (-quad.pos.z).toFixed(3), (quad.pos.y).toFixed(3),
    ll.lat.toFixed(7), ll.lon.toFixed(7), (quad.pos.y - (quad.groundY ?? 0)).toFixed(2), quad.vel.length().toFixed(2),
    (quad.roll / D2R).toFixed(1), (quad.pitch / D2R).toFixed(1), (((Math.PI - quad.yaw) / D2R) % 360 + 360) % 360 | 0,
    quad.throttle.toFixed(3), quad.voltage.toFixed(2), quad.current.toFixed(2), quad.used_mah.toFixed(1), auto ? 'AUTO' : 'PILOT']);
}
const LOG_HEAD = 't_s,mode,armed,east_m,north_m,up_m,lat,lon,agl_m,speed_ms,roll_deg,pitch_deg,heading_deg,throttle,voltage_v,current_a,used_mah,source';
function downloadLog() {
  const blob = new Blob([LOG_HEAD + '\n' + log.map((r) => r.join(',')).join('\n')], { type: 'text/csv' });
  const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = `ardudrone_outdoor_flight_${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.csv`; a.click();
}

// ------------------------------------------------------------------ simulation step
const SUB = 4;   // physics sub-steps per frame (≈ 288 Hz at 72 fps)
let physMs = 0;
function simStep(dt) {
  const t = performance.now();
  Object.assign(sticks, readSticks(dt));
  for (let i = 0; i < SUB; i++) quad.step(dt / SUB, sticks, world);
  physMs = physMs * 0.95 + (performance.now() - t) * 0.05;
  logAcc += dt; if (logAcc >= 0.1) { logAcc -= 0.1; logRow(); if (quad.armed || !quad.landed) addTrack(); }
  if (ghostOn && lap) { ghostT += dt; const s = lapSample(ghostT); placeFromNED(ghost, s); ghost.visible = true; if (ghostT > lap.rows[lap.rows.length - 1][0]) ghostT = lap.rows.find((r) => r[8])[0]; } else if (ghost) ghost.visible = false;
}
function addTrack() {
  if (track.length >= MAXT) return;
  const p = quad.pos.clone(); track.push(p); trackBuf.set([p.x, p.y + 0.05, p.z], (track.length - 1) * 3);
  trackGeom.attributes.position.needsUpdate = true; trackGeom.setDrawRange(0, track.length);
}
function syncDrone() {
  drone.position.copy(quad.pos); drone.quaternion.copy(quad.q);
  for (const p of props) p.obj.rotation.y = p.dir * quad.propAngle;
}

// ------------------------------------------------------------------ HUD + loop
let fps = 0, fAcc = 0, fN = 0, hudAcc = 0;
const clock = new THREE.Clock();
function hudLines() {
  const ll = v2ll(quad.pos), agl = quad.pos.y - (quad.groundY ?? 0);
  const dist = Math.hypot(quad.pos.x - home.x, quad.pos.z - home.z);
  const pct = Math.round(quad.soc * 100);
  const L = [
    `${auto ? 'AUTO lap' : quad.mode}  ${quad.armed ? 'ARMED' : 'DISARMED'}   view: ${CAMS[camMode] ?? 'scripted'}`,
    `Alt ${agl.toFixed(1)} m AGL   Speed ${quad.vel.length().toFixed(1)} m/s   Home ${dist.toFixed(0)} m`,
    `Battery ${quad.voltage.toFixed(1)} V  ${quad.current.toFixed(1)} A  ${pct} %  (${quad.used_mah.toFixed(0)} mAh)`,
    `Throttle ${(quad.throttle * 100).toFixed(0)} %   Flight ${quad.t.toFixed(0)} s   ${fps.toFixed(0)} fps`,
    `${ll.lat.toFixed(6)}, ${ll.lon.toFixed(6)}`,
  ];
  if (live) L.push(`Live link: ${live.msg} (${live.n} msgs)`);
  if (quad.msg) L.push('!' + quad.msg);
  if (pct < 20 && quad.armed) L.push('!Battery low: land now (RTL threshold)');
  return L;
}
function updateHud() {
  const L = hudLines();
  $('hud').innerHTML = L.map((l) => (l.startsWith('!') ? `<b class="warn">${l.slice(1)}</b>` : l)).join('<br>');
  hudMesh.visible = renderer.xr.isPresenting; if (hudMesh.visible) drawVRHud(L);
}
function frame(dtFixed) {
  const dt = typeof dtFixed === 'number' ? dtFixed : Math.min(clock.getDelta(), 0.05);
  fAcc += dt; fN++; if (fAcc >= 0.5) { fps = fN / fAcc; fAcc = 0; fN = 0; }
  if (droneTpl && !paused) { simStep(dt); syncDrone(); updateLive(); }
  updateCamera(dt);
  hudAcc += dt;
  if (hudAcc > 0.2) {
    hudAcc = 0; updateHud();
  }
  renderer.render(scene, camera);
}
let paused = false;

// headless helpers for measurements (screenshots, performance, flight tests)
function runSim(seconds, dt = 1 / 72) { const n = Math.round(seconds / dt); for (let i = 0; i < n; i++) { simStep(dt); } syncDrone(); }
window.__out = {
  THREE, scene, camera, rig, renderer, quad, world, obstacles, groundMeshes, props, timing, PARAMS, track, log,
  get lap() { return lap; }, get lastAuto() { return lastAuto; }, get auto() { return auto; }, get live() { return live; },
  startAuto, resetDrone, AP, runSim, cycleCam, toggleGhost, setCam: (i) => { camMode = i; orbit.enabled = CAMS[i] === 'Free orbit'; }, stopAuto: () => { auto = null; },
  setPaused: (p) => { paused = p; }, snapCam: () => updateCamera(10), updateHud, render: () => renderer.render(scene, camera), keys, sticks, enu2v, lapSample, LOG_HEAD, frame,
  stats: () => ({ calls: renderer.info.render.calls, triangles: renderer.info.render.triangles, geometries: renderer.info.memory.geometries, textures: renderer.info.memory.textures, physMs }),
};

loadAll().then(() => {
  buildLap(); resetDrone(); syncDrone();
  camera.position.set(home.x + 3, 2, home.z + 6); camera.lookAt(drone.position);
  $('loading').remove();
  if (/shot=1/.test(location.search)) $('help').classList.add('hide');
  // setAnimationLoop passes a timestamp (ms) as the 1st argument - call frame() without it, otherwise dt = timestamp
  renderer.setAnimationLoop(/nolook=1/.test(location.search) ? null : () => frame());
  window.__ready = true;
}).catch((e) => { $('loading').textContent = 'Load error: ' + e.message; console.error(e); });
