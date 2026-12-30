import puppeteer from 'puppeteer-core';
import fs from 'fs';
const b = await puppeteer.launch({ executablePath: '/usr/bin/google-chrome', args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'], defaultViewport: { width: 800, height: 450 } });
const p = await b.newPage();
await p.goto('http://localhost:8130/outdoor/?nolook=1', { waitUntil: 'load' });
await p.waitForFunction('window.__ready === true', { timeout: 120000 });
const r = await p.evaluate(() => {
  const o = window.__out, out = {};
  for (const [ds, tilt] of [[1.0, 30], [0.32, 30], [0.32, 20]]) {
    o.quad.p.drag_scale = ds; o.AP.tilt = tilt; o.startAuto(); while (o.auto) o.runSim(10 / 72);
    const a = { ...o.lastAuto }; const series = a.series; delete a.series; delete a.series_fields;
    // cruise check: speed reached at 15 m
    a.max_speed_ms = +Math.max(...series.map((x) => x[9])).toFixed(2);
    out[`drag_${ds}_tilt_${tilt}`] = a; if (ds === 0.32 && tilt === 30) out._series = series;
  }
  // max level speed at 30 deg tilt (ANGLE_MAX default) for both drag settings
  for (const ds of [1.0, 0.32]) { const v = Math.sqrt(0); out[`vmax_30deg_drag_${ds}`] = null; }
  o.quad.p.drag_scale = 0.32; o.AP.tilt = 30;
  return out;
});
const series = r._series; delete r._series;
fs.writeFileSync('/home/user/outdoor/data/auto_lap_series.json', JSON.stringify({ fields: ['t', 'sitl_e', 'sitl_n', 'sitl_u', 'vr_e', 'vr_n', 'vr_u', 'current_a', 'throttle', 'speed_ms'], rows: series }));
fs.writeFileSync('/home/user/outdoor/data/drag_calibration_runs.json', JSON.stringify(r, null, 1));
console.log(JSON.stringify(r, null, 1));
await b.close();
