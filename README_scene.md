# ArduDrone QUAD - outdoor VR at the Vehicle Research Center (step 0.0.02.1)

Live: https://arsylanbaimurat.github.io/vr-lab/outdoor/  (indoor lab 0.0.01: https://arsylanbaimurat.github.io/vr-lab/)

WebXR (three.js) scene of the University of Debrecen Vehicle Research Center (Járműlabor) outdoor area, built from the
project's Blender site model (Jarmulabor_site.blend, OSM + plans, ENU frame, origin 47.5567173 N 21.5889347 E), with the
ArduDrone QUAD (TBS Source One V6 build, quote 576) flying in it.

* Flight model: `src/flight.js` (shared with the indoor lab) with ArduDrone parameters (0.716 kg, T/W 7.2, 6S 1300 mAh) and
  ray-cast collisions against the site (walls, roofs, trees, PV arrays), 300 m / 120 m geofence.
* AUTO lap: the VR flight model follows the ArduPilot SITL lap around the building (assets/sitl_lap_enu.json), time-parameterised,
  and reports RMS tracking error. SITL replay shows the logged flight as an orange ghost.
* Live twin: `tools/mav_ws_bridge.py` turns MAVLink from SITL or the real drone into WebSocket JSON; open `?ws=ws://localhost:8765`.
  Quest 3: `adb reverse tcp:8765 tcp:8765`.
* Controls: keyboard, gamepad / RC transmitter in USB joystick mode, Quest controllers (mode 2). English UI.
* Rebuild: `npx esbuild src/outdoor/main.js --bundle --minify --format=esm --outfile=outdoor/outdoor.js`.
  Assets: `tools/export_outdoor.py SITE.blend DRONE.blend OUT` (pip bpy), `tools/lap_to_enu.py lap_sitl.csv out.json`.
  Measurements: `tools/measure.mjs`, `shots.mjs`, `dragcmp.mjs`, `latency.mjs` (puppeteer-core, headless Chrome).
