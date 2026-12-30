import puppeteer from 'puppeteer-core';
const b = await puppeteer.launch({ executablePath: '/usr/bin/google-chrome', args: ['--no-sandbox', '--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'], defaultViewport: { width: 800, height: 450 } });
const p = await b.newPage();
await p.goto('http://localhost:8130/outdoor/?shot=1&ws=ws://localhost:8765', { waitUntil: 'load' });
await p.waitForFunction('window.__ready === true', { timeout: 120000 });
const r = await p.evaluate(() => new Promise((ok) => {
  const o = window.__out, lat = [], t0 = performance.now(), n0 = o.live.n; let last = null;
  const iv = setInterval(() => { const d = o.live.d; if (d && d !== last) { last = d; lat.push(Date.now() - d.t * 1000); } if (performance.now() - t0 > 10000) { clearInterval(iv); lat.sort((a, b) => a - b); ok({ msgs_per_s: (o.live.n - n0) / 10, n: lat.length, median_ms: lat[lat.length >> 1], p95_ms: lat[Math.floor(lat.length * 0.95)] }); } }, 2);
}));
console.log(JSON.stringify(r));
await b.close();
