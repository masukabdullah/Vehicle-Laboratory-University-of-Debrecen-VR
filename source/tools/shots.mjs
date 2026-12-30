import puppeteer from 'puppeteer-core';
import fs from 'fs';
const OUT = '/home/user/outdoor';
const live = process.argv[2] === 'live';
const b = await puppeteer.launch({ executablePath: '/usr/bin/google-chrome', args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'], defaultViewport: { width: 1600, height: 900 } });
const p = await b.newPage();
p.on('pageerror', (e) => console.log('[pageerror]', e.message));
await p.goto('http://localhost:8130/outdoor/?shot=1&nolook=1' + (live ? '&ws=ws://localhost:8765' : ''), { waitUntil: 'load' });
await p.waitForFunction('window.__ready === true', { timeout: 120000 });
const S = live ? {
  '08_live_mavlink_twin_green': `o.setCam(-1); const t0 = performance.now(); while (performance.now() - t0 < 100) {} ; o.updateLive && 0;`,
} : {
  '01_aerial_south_overview': `o.setCam(-1); o.camera.position.set(25, 70, 110); o.camera.lookAt(15, 0, -10);`,
  '02_drone_on_pad_closeup': `o.setCam(-1); const h = o.world.home; o.camera.position.set(h.x + 0.55, 0.35, h.z + 0.6); o.camera.lookAt(h.x, 0.08, h.z);`,
  '03_pilot_line_of_sight_view': `o.startAuto(); o.runSim(30); o.setCam(2); o.snapCam();`,
  '04_chase_view_over_building': `o.startAuto(); o.runSim(45); o.setCam(0); o.snapCam();`,
  '05_fpv_camera_view': `o.startAuto(); o.runSim(45); o.setCam(1); o.snapCam();`,
  '06_top_vr_track_cyan_vs_sitl_lap_orange': `o.startAuto(); while (o.auto) o.runSim(0.5); o.setCam(-1); o.camera.position.set(14, 150, -12.01); o.camera.lookAt(14, 0, -12);`,
  '07_sitl_ghost_orange_and_vr_drone': `o.startAuto(); o.runSim(52); o.setCam(-1); const a = o.quad.pos, g = o.scene.children.find((c) => c.visible && c !== o.scene && c.type === 'Group' && c.children.length && c.children[0].type !== 'Mesh' && false); const m = a.clone(); o.camera.position.set(m.x + 2.2, m.y + 0.9, m.z + 2.2); o.camera.lookAt(m);`,
};
const stats = {};
for (const [name, code] of Object.entries(S)) {
  if (live) await new Promise((r) => setTimeout(r, 8000));
  stats[name] = await p.evaluate((code, live) => {
    const o = window.__out; o.setPaused(true);
    eval(code);
    if (live) { o.setPaused(false); o.frame(1 / 72); o.setPaused(true); const L = o.live.obj.position; o.camera.position.set(L.x + 2.5, L.y + 1.0, L.z + 2.5); o.camera.lookAt(L); }
    o.updateHud(); o.render();
    const s = o.stats(); o.stopAuto(); o.resetDrone(); return s;
  }, code, live);
  await p.screenshot({ path: `${OUT}/shots/${name}.png` });
}
const f = `${OUT}/data/render_stats${live ? '_live' : ''}.json`;
fs.writeFileSync(f, JSON.stringify(stats, null, 1)); console.log(JSON.stringify(stats));
await b.close();
