import glob, math, os
from pymavlink import mavutil

dirs = sorted(glob.glob(os.path.expanduser("~/flight_logs/flight_*")))
if not dirs:
    raise SystemExit("ERROR: ~/flight_logs/flight_* が見つかりません")
latest_dir = dirs[-1]
tlog_path = os.path.join(latest_dir, "flight.tlog")
print(f"=== OSC & VIBE ANALYSIS ({os.path.basename(latest_dir)}) ===")

mlog = mavutil.mavlink_connection(tlog_path)
t_arm = None
vibes, atts, neds = [], [], []

while True:
    m = mlog.recv_match()
    if m is None:
        break
    ts = getattr(m, "_timestamp", 0.0)
    mt = m.get_type()
    if mt == "HEARTBEAT" and m.type == 2:
        if (m.base_mode & 128) and t_arm is None:
            t_arm = ts
        elif not (m.base_mode & 128) and t_arm is not None and (ts - t_arm) > 1.0:
            break
    if t_arm is None:
        continue
    dt = ts - t_arm
    if 3.0 <= dt <= 6.3:
        if mt == "VIBRATION":
            vibes.append((dt, m.vibration_x, m.vibration_y, m.vibration_z, m.clipping_0, m.clipping_1))
        elif mt == "ATTITUDE":
            atts.append((
                dt,
                math.degrees(m.roll), math.degrees(m.pitch),
                math.degrees(m.rollspeed), math.degrees(m.pitchspeed),
            ))
        elif mt == "LOCAL_POSITION_NED":
            neds.append((dt, m.x, m.y, -m.z, m.vx, m.vy))

print("\n--- 1. VIBRATION (目標 < 30 m/s^2, clip=0) ---")
for dt, vx, vy, vz, c0, c1 in vibes:
    print(f"  t+{dt:4.2f}s | vibe=({vx:5.1f}, {vy:5.1f}, {vz:5.1f}) | clip=({c0},{c1})")

print("\n--- 2. ATTITUDE & ANGULAR RATE (実受信パケット) ---")
for dt, r, p, rs, ps in atts:
    print(f"  t+{dt:4.2f}s | R={r:+6.1f}deg (rate={rs:+6.1f}d/s) | P={p:+6.1f}deg (rate={ps:+6.1f}d/s)")

print("\n--- 3. EKF HORIZONTAL POS & VEL (LOCAL_POSITION_NED) ---")
for dt, x, y, alt, vx, vy in neds:
    print(f"  t+{dt:4.2f}s | pos=({x:+.2f}, {y:+.2f})m alt={alt:+.2f}m | ekf_v=({vx:+.2f}, {vy:+.2f})m/s")
