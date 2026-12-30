#!/usr/bin/env python3
"""MAVLink -> WebSocket bridge for the ArduDrone QUAD outdoor VR twin (step 0.0.02.1).

Reads ArduPilot telemetry (SITL or the real drone through SiK / Pi Zero mavlink-router) and streams
JSON pose messages to the browser page  outdoor/index.html?ws=ws://localhost:8765

  python3 mav_ws_bridge.py udp:127.0.0.1:14552            # SITL via the project's mav_router.py
  python3 mav_ws_bridge.py udpin:0.0.0.0:14550 --rate 20  # real drone (Pi mavlink-router -> this computer)

Quest 3 in VR: connect it with adb and run  adb reverse tcp:8765 tcp:8765  so the page can use ws://localhost:8765
(browsers block plain ws:// to LAN addresses from an https page, but allow localhost).
Needs only pymavlink (the ArduPilot venv has it). No other packages: the WebSocket server uses the standard library.
"""
import argparse, base64, hashlib, json, math, socket, struct, threading, time
from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument('url', nargs='?', default='udp:127.0.0.1:14552')
ap.add_argument('--port', type=int, default=8765)
ap.add_argument('--rate', type=float, default=20.0, help='messages per second sent to the browser')
a = ap.parse_args()

clients, lock = [], threading.Lock()
state = {'t': 0.0, 'lat': None, 'lon': None, 'alt': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
         'mode': '', 'armed': False, 'volt': None, 'curr': None, 'pct': None, 'gs': 0.0}

def ws_server():
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', a.port)); srv.listen(5)
    print(f'WebSocket on ws://localhost:{a.port}')
    while True:
        c, addr = srv.accept()
        try:
            req = c.recv(4096).decode('latin1')
            key = next(l.split(':', 1)[1].strip() for l in req.split('\r\n') if l.lower().startswith('sec-websocket-key'))
            acc = base64.b64encode(hashlib.sha1((key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
            c.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                       f'Sec-WebSocket-Accept: {acc}\r\n\r\n').encode())
            with lock: clients.append(c)
            print('browser connected', addr)
        except Exception as e:
            print('handshake failed', e); c.close()

def send_all(text):
    data = text.encode(); n = len(data)
    hdr = bytes([0x81, n]) if n < 126 else bytes([0x81, 126]) + struct.pack('>H', n)
    with lock:
        for c in clients[:]:
            try: c.sendall(hdr + data)
            except OSError: clients.remove(c); print('browser disconnected')

threading.Thread(target=ws_server, daemon=True).start()
m = mavutil.mavlink_connection(a.url)
print('waiting for heartbeat on', a.url); m.wait_heartbeat(); print('vehicle found, system', m.target_system)
for sid, rate in ((mavutil.mavlink.MAV_DATA_STREAM_POSITION, 10), (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, 20), (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2)):
    m.mav.request_data_stream_send(m.target_system, m.target_component, sid, rate, 1)
last = 0.0
while True:
    msg = m.recv_match(blocking=True, timeout=1.0)
    if msg is not None:
        t = msg.get_type()
        if t == 'GLOBAL_POSITION_INT':
            state.update(lat=msg.lat / 1e7, lon=msg.lon / 1e7, alt=msg.relative_alt / 1000.0, gs=math.hypot(msg.vx, msg.vy) / 100.0)
        elif t == 'ATTITUDE':
            state.update(roll=msg.roll, pitch=msg.pitch, yaw=msg.yaw)
        elif t == 'SYS_STATUS':
            state.update(volt=msg.voltage_battery / 1000.0, curr=msg.current_battery / 100.0, pct=msg.battery_remaining)
        elif t == 'HEARTBEAT' and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            state.update(mode=m.flightmode, armed=bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
    now = time.time()
    if state['lat'] is not None and now - last >= 1.0 / a.rate:
        last = now; state['t'] = now; send_all(json.dumps(state))
