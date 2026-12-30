# Convert the ArduPilot SITL lap log (lap_sitl.csv, V5 SITL frame, 2026-10-30) to the local ENU frame of the site model.
import csv, json, math, sys
LAT0, LON0, R = 47.5567173, 21.5889347, 6378137.0
src, dst = sys.argv[1], sys.argv[2]
out = []
for r in csv.DictReader(open(src)):
    if not r['lat']: continue
    lat, lon = float(r['lat']), float(r['lon'])
    n = math.radians(lat - LAT0) * R; e = math.radians(lon - LON0) * R * math.cos(math.radians(LAT0))
    f = lambda k: float(r[k]) if r[k] not in ('', None) else None
    out.append([round(float(r['t']), 2), round(e, 3), round(n, 3), round(f('rel_alt'), 3), round(math.radians(f('yaw') or 0), 4),
                round(math.radians(f('roll') or 0), 4), round(math.radians(f('pitch') or 0), 4), r['mode'], int(r['armed'] or 0), f('volt'), f('curr')])
json.dump({'source': 'ArduPilot SITL (arducopter, V5 frame 0.703 kg), lap around the Jarmulabor building, 2026-10-30',
           'origin': [LAT0, LON0], 'units': 'm, rad (log attitude is in degrees and converted here)', 'fields': ['t', 'e', 'n', 'u', 'yaw', 'roll', 'pitch', 'mode', 'armed', 'volt', 'curr'], 'rows': out},
          open(dst, 'w'), separators=(',', ':'))
ee = [o[1] for o in out]; nn = [o[2] for o in out]; uu = [o[3] for o in out]
L = sum(math.dist(out[i][1:4], out[i - 1][1:4]) for i in range(1, len(out)))
print(len(out), 'rows', 't', out[0][0], out[-1][0], 'E', min(ee), max(ee), 'N', min(nn), max(nn), 'U max', max(uu), 'path m', round(L, 1), set(o[7] for o in out))
