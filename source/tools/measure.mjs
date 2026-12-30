import puppeteer from 'puppeteer-core';
import fs from 'fs';
const OUT = '/home/user/outdoor';
const b = await puppeteer.launch({ executablePath: '/usr/bin/google-chrome', args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'], defaultViewport: { width: 1600, height: 900 } });
const p = await b.newPage();
p.on('pageerror', (e) => console.log('[pageerror]', e.message));
const tNav = Date.now();
await p.goto('http://localhost:8130/outdoor/?shot=1&nolook=1', { waitUntil: 'load' });
await p.waitForFunction('window.__ready === true', { timeout: 120000 });
const loadWall = Date.now() - tNav;
const res = {};
res.load = await p.evaluate((w) => ({ ...window.__out.timing, page_to_ready_ms: w }), loadWall);
// --- 1. hover endurance (ALT_HOLD at 5 m until 20 % and until cut-off)
res.hover = await p.evaluate(() => {
  const o = window.__out, q = o.quad; o.resetDrone(); q.arm(0);
  o.keys.KeyW = true; let t = 0; while (q.pos.y < 5 && t < 20) { o.runSim(0.1); t += 0.1; } o.keys.KeyW = false;
  o.runSim(3);
  const thr = [], cur = []; let t20 = null, tcut = null; const t0 = q.t;
  while (q.armed && q.t - t0 < 1500) { o.runSim(0.5); thr.push(q.throttle); cur.push(q.current); if (t20 === null && q.soc <= 0.2) t20 = q.t - t0; }
  tcut = q.t - t0;
  const mean = (a) => a.reduce((s, x) => s + x, 0) / a.length;
  return { hover_throttle_start: +thr[2].toFixed(3), hover_throttle_mean: +mean(thr).toFixed(3), hover_current_start_a: +cur[2].toFixed(2), hover_current_mean_a: +mean(cur).toFixed(2),
    min_to_20pct: +(t20 / 60).toFixed(2), min_to_cutoff: +(tcut / 60).toFixed(2), cutoff_msg: q.msg, twr: +q.twr.toFixed(2), hover_thr_theory: +Math.sqrt(1 / q.twr).toFixed(3) };
});
// --- 2. ALT_HOLD step 0 -> 10 m (climb rate stick full)
res.climb = await p.evaluate(() => {
  const o = window.__out, q = o.quad; o.resetDrone(); q.arm(0);
  const rows = []; o.keys.KeyW = true; let t = 0;
  while (t < 12) { o.runSim(0.05); t += 0.05; if (q.pos.y >= 10 && o.keys.KeyW) { o.keys.KeyW = false; rows.push(['release', t]); } rows.push([+t.toFixed(2), +q.pos.y.toFixed(3), +q.vel.y.toFixed(3)]); }
  o.keys.KeyW = false;
  const ys = rows.filter((r) => typeof r[0] === 'number'); const peak = Math.max(...ys.map((r) => r[1]));
  return { climb_rate_ms: 2.5, peak_m: +peak.toFixed(2), final_m: ys[ys.length - 1][1], overshoot_m: +(peak - ys[ys.length - 1][1]).toFixed(2), series: ys.filter((_, i) => i % 4 === 0) };
});
// --- 3. collision tests: fly into the north block wall at 6 m/s, and land on its roof
res.collision = await p.evaluate(() => {
  const o = window.__out, q = o.quad, V = o.THREE.Vector3; const out = {};
  for (const sp of [2, 6]) {
    o.resetDrone(); q.arm(0); o.runSim(0.5); q.pos.copy(o.enu2v(30, 29.2, 2)); q.altTarget = q.pos.y; q.vel.set(-sp, 0, 0);
    let t = 0, minE = 99; while (t < 3 && !q.crashed) { o.runSim(1 / 72); t += 1 / 72; minE = Math.min(minE, q.pos.x); }
    out[`wall_${sp}ms`] = { crashed: q.crashed, msg: q.msg, min_east_m: +minE.toFixed(2), wall_east_m: 23.9 };
  }
  o.resetDrone(); q.arm(0); o.runSim(0.3); q.pos.copy(o.enu2v(16, 30, 8)); q.altTarget = 8; q.vel.set(0, 0, 0);
  o.keys.KeyS = true; let t = 0; while (t < 8) { o.runSim(0.1); t += 0.1; } o.keys.KeyS = false;
  out.roof_landing = { landed: q.landed, height_m: +q.pos.y.toFixed(2), roof_height_m_model: 5.8, note: 'low roof of the site model at (16 E, 30 N)', crashed: q.crashed };
  return out;
});
// --- 4. AUTO lap: VR flight model follows the SITL lap (time-parameterised)
res.auto = await p.evaluate(() => {
  const o = window.__out; o.startAuto(); const t0 = performance.now(); let n = 0;
  while (o.auto && n < 50000) { o.runSim(1 / 72 * 10); n++; }
  return { ...o.lastAuto, wall_ms_for_sim: +(performance.now() - t0).toFixed(0), gains: o.AP };
});
fs.writeFileSync(`${OUT}/data/auto_lap_series.json`, JSON.stringify({ fields: res.auto.series_fields, rows: res.auto.series }));
delete res.auto.series;
res.auto.log_rows = await p.evaluate(() => window.__out.log.length);
const csv = await p.evaluate(() => window.__out.LOG_HEAD + '\n' + window.__out.log.map((r) => r.join(',')).join('\n'));
fs.writeFileSync(`${OUT}/data/vr_flight_log_auto_lap.csv`, csv);
// --- 5. physics cost per frame (4 sub-steps + ray casts), in the browser JS engine
res.phys = await p.evaluate(() => {
  const o = window.__out, q = o.quad; o.startAuto(); for (let i = 0; i < 72 * 20; i++) o.runSim(1 / 72); // 20 s of flight
  const N = 72 * 30, t0 = performance.now(); for (let i = 0; i < N; i++) o.runSim(1 / 72);
  return { ms_per_frame: +((performance.now() - t0) / N).toFixed(3), frames: N, note: 'sim step incl. 4 physics sub-steps, swept ray cast and ground ray cast, no rendering' };
});
await p.evaluate(() => { window.__out.resetDrone(); });
// --- 6. screenshots + render statistics per view
const shots = [
  ['01_aerial_south_overview', (o) => { o.camera.position.set(25, 70, 110); o.camera.lookAt(15, 0, -10); }],
  ['02_drone_on_pad_closeup', (o) => { const h = o.world.home; o.camera.position.set(h.x + 0.55, 0.35, h.z + 0.6); o.camera.lookAt(h.x, 0.08, h.z); }],
  ['03_pilot_line_of_sight', (o) => { o.setCam(2); }],
  ['04_in_flight_over_building_chase', (o) => { o.setCam(0); }],
  ['05_fpv_camera', (o) => { o.setCam(1); }],
  ['06_vr_track_vs_sitl_lap_top', (o) => { o.camera.position.set(14, 150, -12.01); o.camera.lookAt(14, 0, -12); }],
  ['07_sitl_ghost_and_vr_drone', null],
];
res.render = {};
for (const [name, fn] of shots) {
  const st = await p.evaluate((name, fnSrc) => {
    const o = window.__out, q = o.quad, f = fnSrc ? eval(fnSrc) : null;
    o.setCam(-1);
    if (name.startsWith('04') || name.startsWith('05')) { o.startAuto(); o.runSim(38); if (o.auto) o.auto.t1 = 1e9; }
    if (name.startsWith('03')) { o.startAuto(); o.runSim(9); }
    if (name.startsWith('06')) { o.startAuto(); while (o.auto) o.runSim(0.5); }
    if (name.startsWith('07')) { o.startAuto(); o.runSim(52); const g = o.quad.pos; o.camera.position.set(g.x + 7, g.y + 3, g.z + 7); o.camera.lookAt(g); }
    if (f) f(o);
    for (let i = 0; i < 30; i++) o.frame();   // let the chase camera settle (sim continues)
    if (name.startsWith('01') || name.startsWith('02') || name.startsWith('06') || name.startsWith('07')) { o.setPaused(true); if (f) f(o); if (name.startsWith('07')) { const g = o.quad.pos; o.camera.position.set(g.x + 6, g.y + 2.5, g.z + 6); o.camera.lookAt(g); } o.frame(); o.setPaused(false); }
    const s = o.stats();
    return s;
  }, name, fn ? fn.toString() : null);
  await p.screenshot({ path: `${OUT}/shots/${name}.png` });
  res.render[name] = st;
  await p.evaluate(() => { const o = window.__out; o.stopAuto(); o.resetDrone(); o.setPaused(false); });
}
fs.writeFileSync(`${OUT}/data/measurements.json`, JSON.stringify(res, null, 1));
console.log(JSON.stringify(res, null, 1).slice(0, 4000));
await b.close();
