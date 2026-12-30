ArduDrone QUAD - Vehicle Research Center outdoor scene - source code
outdoor/main.js (scene, cameras, HUD, AUTO lap, live MAVLink twin), flight.js (flight model, shared with VR Lab),
tools/ (Blender export, SITL lap -> ENU, mav_ws_bridge.py for the live twin, Puppeteer measurement scripts).
2026-12-30 fix: the animation loop passed the browser timestamp as the time step, so flight time and battery
ran away and the drone could not be flown. Fixed in outdoor/main.js (setAnimationLoop(() => frame())).
Build the website file outdoor.js (Node.js 18+):
  npm install
  npx esbuild outdoor/main.js --bundle --format=esm --minify --outfile=outdoor.js
then copy outdoor.js into the ArduDrone_outdoor_website package.
