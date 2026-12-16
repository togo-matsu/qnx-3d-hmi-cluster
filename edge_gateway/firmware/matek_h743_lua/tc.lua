-- tc.lua (v9.12): Velocity-Arrested Horizontal Drop & Throw + Catch
local M_STAB, M_ALTH, M_GUID, M_LAND = 0, 2, 4, 9
local S_IDLE, S_WAIT, S_REC, S_HO, S_GHLD, S_CATCH = 0, 1, 2, 3, 4, 5

local st, t0, imp_t0, rty_t0 = S_IDLE, millis(), millis(), millis()
local had_imp, ann = false, false
local lg_n, lv_n, cl_n, stop_n, arr_ms = 0, 0, 0, 0, 0
local r_hist, a_rng = {}, {}

local function get_rng()
  local d = rangefinder:distance_cm_orient(25)
  return (d ~= nil and d > 0) and d or -1
end

local function get_vrng(r, p)
  local d = get_rng()
  if d <= 0 then return -1 end
  local c = math.cos(r) * math.cos(p)
  return (c >= 0.35) and (d * c) or -1
end

local function get_vz_dn()
  local v = ahrs:get_velocity_NED()
  if v ~= nil then return v:z() end
  return nil
end

local function set_rc(ch3)
  local vals = {1500, 1500, ch3, 1500}
  for i = 1, 4 do
    local c = rc:get_channel(i)
    if c ~= nil then c:set_override(vals[i]) end
  end
end

local function clr_rc()
  for i = 1, 4 do
    local c = rc:get_channel(i)
    if c ~= nil then c:set_override(0) end
  end
end

local function send_vz(vz)
  local v = Vector3f()
  v:x(0); v:y(0); v:z(vz)
  vehicle:set_target_velocity_NED(v)
end

local function hold_tof_alt(vr, tgt_cm, max_up)
  local mu = max_up or 0.50
  local pos = ahrs:get_relative_position_NED_origin()
  if pos ~= nil and vr > 0 then
    local err_up = (tgt_cm - vr) / 100.0
    if err_up > 0.55 then err_up = 0.55 elseif err_up < -0.35 then err_up = -0.35 end
    local tgt = Vector3f()
    tgt:x(pos:x()); tgt:y(pos:y()); tgt:z(pos:z() - err_up)
    local vel = Vector3f()
    vel:x(0); vel:y(0)
    local vz = -err_up * 1.2
    if vz < -mu then vz = -mu elseif vz > 0.25 then vz = 0.25 end
    vel:z(vz)
    if vehicle:set_target_posvel_NED(tgt, vel) then return 1 end
  end
  send_vz((vr > 0 and vr < tgt_cm - 5) and -mu or 0)
  return 0
end

local function rst(restore)
  clr_rc()
  if restore then
    param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
  end
  param:set("SCR_USER1", 0); param:set("SCR_USER2", 0)
  st, had_imp, ann = S_IDLE, false, false
  lg_n, lv_n, cl_n, stop_n, arr_ms = 0, 0, 0, 0, 0
  r_hist, a_rng = {}, {}
end

local function chk_ceil()
  local v = get_vrng(ahrs:get_roll(), ahrs:get_pitch())
  cl_n = (v >= 165) and (cl_n + 1) or 0
  if cl_n >= 3 then
    param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
    vehicle:set_mode(M_LAND); clr_rc(); param:set("SCR_USER1", 0); st = S_IDLE
    gcs:send_text(4, string.format("THROW CEILING LAND (%.0fcm)", v))
    return true
  end
  return false
end

local function enter_ghld(now, vr, vz)
  param:set("ANGLE_MAX", 2500); param:set("DISARM_DELAY", 2)
  clr_rc()
  local pv = hold_tof_alt(vr, 80.0, 0.50)
  st, t0, ann = S_GHLD, now, false
  local vzs = (vz ~= nil) and string.format("%+.2f", vz) or "na"
  gcs:send_text(6, string.format("THROW ARRESTED: GUIDED lift %.0fcm (vz=%s pv=%d)", vr, vzs, pv))
end

param:set("SCR_USER1", 0); param:set("SCR_USER2", 0)
param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
gcs:send_text(6, "THROW_CATCH Lua v9.12 ready")

function update()
  local u1 = param:get("SCR_USER1") or 0
  local u2 = param:get("SCR_USER2") or 0
  local now = millis()

  if st ~= S_IDLE and st ~= S_GHLD and u1 == 0 and u2 == 0 then
    rst(true); return update, 100
  end

  if st == S_IDLE then
    if u1 == 1 then
      if arming:is_armed() then
        gcs:send_text(4, "THROW rejected: already armed")
        rst(false); return update, 100
      end
      param:set("DISARM_DELAY", 0); param:set("ANGLE_MAX", 4500)
      set_rc(1150); vehicle:set_mode(M_STAB); arming:arm()
      st, t0, had_imp, ann = S_WAIT, now, false, false
      lg_n, lv_n, cl_n, stop_n, arr_ms, a_rng = 0, 0, 0, 0, 0, {}
      gcs:send_text(6, "THROW READY v9.12 (idle 12s): level drop ok")
      return update, 20
    elseif u2 == 1 then
      if not arming:is_armed() then
        gcs:send_text(4, "CATCH rejected: not armed")
        rst(false); return update, 100
      end
      st, t0, r_hist = S_CATCH, now, {}
      gcs:send_text(6, "CATCH READY: palm under drone (15s)")
      return update, 20
    end
    return update, 100
  end

  if st == S_WAIT then
    local el = (now - t0):toint()
    if vehicle:get_mode() == M_LAND then
      arming:disarm(); gcs:send_text(4, "THROW ABORT: LAND"); rst(true); return update, 100
    end
    if el > 1200 and not arming:is_armed() then
      gcs:send_text(4, "THROW ABORT: disarmed"); rst(true); return update, 100
    end
    set_rc(1150)
    if el > 12000 then
      arming:disarm(); gcs:send_text(4, "THROW TIMEOUT: disarmed"); rst(true); return update, 100
    end
    if el < 500 or not arming:is_armed() then return update, 20 end
    local acc = ahrs:get_accel()
    if acc ~= nil then
      local g = acc:length()
      if g > 12.2 then had_imp = true; imp_t0 = now end
      if had_imp and (now - imp_t0):toint() > 900 then had_imp = false end
      local th = had_imp and 5.2 or 4.8
      lg_n = (g < th) and (lg_n + 1) or 0
      if lg_n >= 2 then
        set_rc(1460); st, t0, ann = S_REC, now, false
        lv_n, cl_n, stop_n, arr_ms, a_rng = 0, 0, 0, 0, {}
        gcs:send_text(6, "THROW DETECTED: leveling & arresting")
      end
    end
    return update, 20
  end

  if st == S_REC then
    local el = (now - t0):toint()
    if not arming:is_armed() or vehicle:get_mode() == M_LAND then rst(true); return update, 100 end
    if chk_ceil() then return update, 100 end
    local r, p = ahrs:get_roll(), ahrs:get_pitch()
    local tilt = math.max(math.abs(math.deg(r)), math.abs(math.deg(p)))
    local vr, vz = get_vrng(r, p), get_vz_dn()
    lv_n = (tilt < 18.0) and (lv_n + 1) or 0
    local tof_fall = false
    if vr > 15 then
      table.insert(a_rng, vr)
      if #a_rng > 4 then table.remove(a_rng, 1) end
      if #a_rng >= 3 and (a_rng[#a_rng] - a_rng[1]) < -2.0 then tof_fall = true end
    end
    local hi = (vr >= 135)
    if tilt > 22.0 and el < 650 then set_rc(1340); return update, 20 end
    arr_ms = arr_ms + 20
    if not ann then
      ann = true
      gcs:send_text(6, string.format("THROW UPRIGHT (%.0fdeg): arresting", tilt))
    end
    local has_v = (vz ~= nil) or (#a_rng >= 3)
    local fast_fall = (vz ~= nil and vz > 0.65) or (not has_v and arr_ms <= 300)
    local falling = tof_fall or (vz ~= nil and vz > 0.18) or (not has_v and arr_ms < 460)
    local climbing = (vz ~= nil and vz < -0.20)
    if hi and not falling then set_rc(1440)
    elseif climbing then set_rc(1450)
    elseif arr_ms <= 20 then set_rc(1500)
    elseif arr_ms <= 40 then set_rc(1560)
    elseif arr_ms <= 60 then set_rc(1620)
    elseif arr_ms <= 80 then set_rc(1670)
    elseif fast_fall and arr_ms <= 400 then set_rc(1705)
    elseif falling and arr_ms <= 660 then set_rc(1660)
    elseif falling and arr_ms <= 860 then set_rc(1610)
    else set_rc(1515) end
    local is_lv = (lv_n >= 3)
    stop_n = (not falling and is_lv) and (stop_n + 1) or 0
    if (hi and not falling and is_lv) or (arr_ms >= 200 and stop_n >= 3) or arr_ms >= 840 or el >= 1300 then
      if vr > 0 and vr < 12 then
        param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
        vehicle:set_mode(M_LAND); clr_rc(); param:set("SCR_USER1", 0); st = S_IDLE
        gcs:send_text(4, string.format("THROW LOW ALT LAND (%.0fcm)", vr))
        return update, 100
      end
      if vehicle:set_mode(M_GUID) then
        enter_ghld(now, vr, vz); return update, 50
      else
        set_rc(1500); vehicle:set_mode(M_ALTH)
        st, rty_t0 = S_HO, now
        gcs:send_text(6, "THROW HANDOFF: waiting GUIDED")
        return update, 20
      end
    end
    return update, 20
  end

  if st == S_HO then
    local el = (now - t0):toint()
    if not arming:is_armed() or vehicle:get_mode() == M_LAND then rst(true); return update, 100 end
    if chk_ceil() then return update, 100 end
    set_rc(1500)
    if (now - rty_t0):toint() >= 60 then
      rty_t0 = now
      if vehicle:set_mode(M_GUID) then
        enter_ghld(now, get_vrng(ahrs:get_roll(), ahrs:get_pitch()), get_vz_dn())
        return update, 50
      end
    end
    if el >= 1500 then
      param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
      vehicle:set_mode(M_LAND); clr_rc(); param:set("SCR_USER1", 0); st = S_IDLE
      gcs:send_text(4, "THROW HANDOFF TIMEOUT: LAND"); return update, 100
    end
    return update, 20
  end

  if st == S_GHLD then
    local el = (now - t0):toint()
    if not arming:is_armed() or vehicle:get_mode() ~= M_GUID or u2 == 1 then
      param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
      param:set("SCR_USER1", 0); st = S_IDLE; return update, 100
    end
    if chk_ceil() then return update, 100 end
    local vr = get_vrng(ahrs:get_roll(), ahrs:get_pitch())
    local tgt_cm, max_up = 80.0, 0.50
    if el >= 1500 then
      if not ann then
        ann = true
        gcs:send_text(6, string.format("THROW STAGE2: lift %.0fcm -> 110cm", vr))
      end
      local frac = math.min(1.0, (el - 1500) / 1500.0)
      tgt_cm = 80.0 + 30.0 * frac
      max_up = 0.28
    end
    local pv = hold_tof_alt(vr, tgt_cm, max_up)
    if vr >= 125 or (el >= 3400 and vr >= 104) or el >= 4500 then
      send_vz(0)
      param:set("ANGLE_MAX", 1000); param:set("DISARM_DELAY", 2)
      param:set("SCR_USER1", 0); st = S_IDLE
      gcs:send_text(6, string.format("THROW COMPLETE: GUIDED at %.0fcm (pv=%d)", vr, pv))
      return update, 100
    end
    return update, 50
  end

  if st == S_CATCH then
    local el = (now - t0):toint()
    if not arming:is_armed() or vehicle:get_mode() == M_LAND then rst(false); return update, 100 end
    if el > 15000 then gcs:send_text(6, "CATCH TIMEOUT"); rst(false); return update, 100 end
    if math.abs(math.deg(ahrs:get_roll())) > 24.0 or math.abs(math.deg(ahrs:get_pitch())) > 24.0 then
      set_rc(1100); arming:disarm(); gcs:send_text(6, "CATCH DISARM: tilt"); rst(false); return update, 100
    end
    local d = get_rng()
    if d > 0 then
      table.insert(r_hist, d)
      if #r_hist > 10 then table.remove(r_hist, 1) end
      if d <= 14.0 or (d <= 28.0 and (r_hist[1] - d) >= 22.0) then
        set_rc(1100); arming:disarm()
        gcs:send_text(6, string.format("CATCH DISARM: palm %.0fcm", d))
        rst(false); return update, 100
      end
    end
    return update, 20
  end
  return update, 100
end
return update, 100
