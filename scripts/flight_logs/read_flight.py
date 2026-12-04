import csv, glob, os
from pymavlink import mavutil

dirs = sorted(glob.glob(os.path.expanduser("~/flight_logs/flight_*")))
if not dirs:
    raise SystemExit("ERROR: ~/flight_logs/flight_* が見つかりません")
latest_dir = dirs[-1]
diag_path = os.path.join(latest_dir, "diag.csv")
tlog_path = os.path.join(latest_dir, "flight.tlog")

rows = [r for r in csv.DictReader(open(diag_path)) if r.get("armed") == "1"]
print(f"=== 1. DIAG.CSV ({os.path.basename(latest_dir)} | ARMED={len(rows)*0.05:.1f}s) ===")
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
        f"  t+{dt:4.2f}s | {r.get('mode',''):9s} | rng={rng:.2f}m ekf={ekf:+.2f}m tgt={tgt:+.2f}m | "
        f"thr={thr:2d}% V={bat:.2f} | R={rol:+5.1f} P={pit:+5.1f} | "
        f"vx={vx:+.2f} vy={vy:+.2f} Q={fq:>2s} | M={m_str}"
    )

print("\n=== 2. TLOG STATUSTEXT & ALT_ERROR ===")
mlog = mavutil.mavlink_connection(tlog_path)
t_arm = None
while True:
    m = mlog.recv_match()
    if m is None:
        break
    ts = getattr(m, "_timestamp", 0.0)
    mt = m.get_type()
    if mt == "HEARTBEAT" and m.type == 2:
        if (m.base_mode & 128) and t_arm is None:
            t_arm = ts
    if mt == "STATUSTEXT" and "EKF3 IMU" not in m.text:
        dt_s = f"t+{ts - t_arm:4.2f}s" if t_arm else "pre-arm"
        print(f"  [{dt_s}] STATUSTEXT: {m.text}")
    elif mt == "NAV_CONTROLLER_OUTPUT" and t_arm is not None and (ts - t_arm) >= 1.5:
        print(f"  [t+{ts - t_arm:4.2f}s] alt_error={m.alt_error:+.2f}m")
