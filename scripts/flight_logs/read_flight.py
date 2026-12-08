import csv, glob, os
from pymavlink import mavutil

dirs = sorted(glob.glob(os.path.expanduser("~/flight_logs/flight_*")))
if not dirs:
    raise SystemExit("ERROR: ~/flight_logs/flight_* が見つかりません")
latest_dir = dirs[-1]
diag_path = os.path.join(latest_dir, "diag.csv")
tlog_path = os.path.join(latest_dir, "flight.tlog")

# 複数回ARMが含まれる場合は「最後のフライト区間(ARMED連続ブロック)」のみ抽出
all_armed = [r for r in csv.DictReader(open(diag_path)) if r.get("armed") == "1"]
blocks = []
for r in all_armed:
    ts = float(r["ts"])
    if not blocks or (ts - float(blocks[-1][-1]["ts"])) > 1.5:
        blocks.append([r])
    else:
        blocks[-1].append(r)

rows = blocks[-1] if blocks else []
dur = (float(rows[-1]["ts"]) - float(rows[0]["ts"])) if len(rows) >= 2 else 0.0
print(f"=== 1. DIAG.CSV ({os.path.basename(latest_dir)} | Flight #{len(blocks)} | ARMED={dur:.1f}s) ===")
t0 = float(rows[0]["ts"]) if rows else 0.0

for r in rows[::5]:
    dt = float(r["ts"]) - t0
    rng = float(r.get("range_m", -1))
    ekf = float(r.get("ekf_alt_m", 0))
    tgt = float(r.get("tgt_alt_m", 0))
    thr = int(float(r.get("thr_pct", 0)))
    bat = float(r.get("bat_v", 0))
    rol = float(r.get("roll_deg", 0))
    pit = float(r.get("pitch_deg", 0))
    vx = float(r.get("flow_vx", 0))
    vy = float(r.get("flow_vy", 0))
    fq = r.get("flow_q", "0")
    m_str = f"{r.get('m1','0')}/{r.get('m2','0')}/{r.get('m3','0')}/{r.get('m4','0')}"
    print(
        f"  t+{dt:5.2f}s | {r.get('mode',''):9s} | rng={rng:.2f}m ekf={ekf:+.2f}m tgt={tgt:+.2f}m | "
        f"thr={thr:2d}% V={bat:.2f} | R={rol:+5.1f} P={pit:+5.1f} | "
        f"vx={vx:+.2f} vy={vy:+.2f} Q={fq:>2s} | M={m_str}"
    )

print("\n=== 2. TLOG STATUSTEXT & ALT_ERROR (Last Flight Only) ===")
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
mlog = mavutil.mavlink_connection(tlog_path)
while True:
    m = mlog.recv_match()
    if m is None:
        break
    ts = getattr(m, "_timestamp", 0.0)
    if ts < (t_start - 1.0) or ts > (t_end + 1.0):
        continue
    mt = m.get_type()
    if mt == "STATUSTEXT" and "EKF3 IMU" not in m.text:
        dt_s = f"t+{ts - t_start:+5.2f}s"
        print(f"  [{dt_s}] STATUSTEXT: {m.text}")
    elif mt == "NAV_CONTROLLER_OUTPUT" and t_start <= ts <= t_end:
        print(f"  [t+{ts - t_start:5.2f}s] alt_error={m.alt_error:+.2f}m")
