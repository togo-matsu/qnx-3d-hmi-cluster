import glob, math, os
from pymavlink import mavutil

dirs = sorted(glob.glob(os.path.expanduser("~/flight_logs/flight_*")))
if not dirs:
    raise SystemExit("ERROR: ~/flight_logs/flight_* が見つかりません")
latest_dir = dirs[-1]
tlog_path = os.path.join(latest_dir, "flight.tlog")

mlog = mavutil.mavlink_connection(tlog_path)
segments = []
cur_arm = None
prev_armed = False
while True:
    m = mlog.recv_match(type="HEARTBEAT")
    if m is None:
        break
    if m.type == 2:
        ts = getattr(m, "_timestamp", 0.0)
        is_arm = bool(m.base_mode & 128)
        if is_arm and not prev_armed:
            cur_arm = ts
        elif not is_arm and prev_armed and cur_arm is not None:
            segments.append((cur_arm, ts))
            cur_arm = None
        prev_armed = is_arm
if cur_arm is not None:
    segments.append((cur_arm, float("inf")))

t_start, t_end = segments[-1] if segments else (0.0, float("inf"))
print(f"=== OSC & VIBE ANALYSIS ({os.path.basename(latest_dir)} | Flight #{len(segments)}) ===")

mlog = mavutil.mavlink_connection(tlog_path)
vibes, atts, neds = [], [], []
while True:
    m = mlog.recv_match()
    if m is None:
        break
    ts = getattr(m, "_timestamp", 0.0)
    if ts < t_start or ts > t_end:
        continue
    dt = ts - t_start
    mt = m.get_type()
    if mt == "VIBRATION":
        vibes.append((dt, m.vibration_x, m.vibration_y, m.vibration_z, m.clipping_0, m.clipping_1))
    elif mt == "ATTITUDE":
        atts.append((dt, math.degrees(m.roll), math.degrees(m.pitch), math.degrees(m.rollspeed), math.degrees(m.pitchspeed)))
    elif mt == "LOCAL_POSITION_NED":
        neds.append((dt, m.x, m.y, -m.z, m.vx, m.vy))

print("\n--- 1. VIBRATION (目標 < 30 m/s^2, clip=0) ---")
for dt, vx, vy, vz, c0, c1 in vibes[::2][:20]:
    print(f"  t+{dt:5.2f}s | vibe=({vx:5.1f}, {vy:5.1f}, {vz:5.1f}) | clip=({c0},{c1})")

print("\n--- 2. ATTITUDE & ANGULAR RATE ---")
for dt, r, p, rs, ps in atts[::2][:20]:
    print(f"  t+{dt:5.2f}s | R={r:+6.1f}deg (rate={rs:+6.1f}d/s) | P={p:+6.1f}deg (rate={ps:+6.1f}d/s)")

print("\n--- 3. EKF HORIZONTAL POS & VEL (LOCAL_POSITION_NED) ---")
for dt, x, y, alt, vx, vy in neds[::2][:20]:
    print(f"  t+{dt:5.2f}s | pos=({x:+.2f}, {y:+.2f})m alt={alt:+.2f}m | ekf_v=({vx:+.2f}, {vy:+.2f})m/s")
