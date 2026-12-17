#!/usr/bin/env python3
"""
humanlike: longitudinal checks for the 1.0-c3 humanlike commits, compared side by side between groups of routes
(for example B logs vs 1.0-c3 logs).

  uv run --no-project --python 3.12 --with pycapnp --with zstandard --with numpy python long_check.py \\
    --group B  /Volumes/500SSD/OP/openpilot-0111/cereal  /Volumes/500SSD/OP/humanlike-drive/logs/rlog/00000087 \\
    --group 10 <1.0-c3 repo>/openpilot/cereal:<1.0-c3 repo>/opendbc_repo/opendbc/car  <dir with the 1.0-c3 segments>

A route argument is a segment dir, a dir holding segment dirs, or a path prefix like .../rlog/00000087 (all its
segments). Every metric names the commit it checks. Only engaged openpilot-long driving is used.
"""
import argparse
import glob
import os
import sys
from collections import Counter
from multiprocessing import Pool

import numpy as np

DT = 0.01  # carState grid
LOW_V = 40 / 3.6


def load_schema(cereal_dir):
  """cereal_dir holds log.capnp; extra import dirs may follow after ':' (1.0: <repo>/opendbc_repo/opendbc/car)"""
  import capnp
  capnp.remove_import_hook()
  dirs = cereal_dir.split(":")
  return capnp.load(os.path.join(dirs[0], "log.capnp"), imports=dirs)


def find_rlogs(arg):
  if os.path.isfile(arg):
    return [arg]
  if os.path.isfile(os.path.join(arg, "rlog.zst")):
    return [os.path.join(arg, "rlog.zst")]
  paths = glob.glob(os.path.join(arg, "*", "rlog.zst")) or glob.glob(arg + "*/rlog.zst")
  return sorted(paths, key=lambda p: (os.path.dirname(p).rsplit("--", 1)[0], int(os.path.dirname(p).rsplit("--", 1)[-1])))


def _g(obj, name, default=0.0):
  try:
    return getattr(obj, name)
  except Exception:
    return default


def read_segment(args):
  cereal_dir, path = args
  import zstandard
  log = load_schema(cereal_dir)
  with open(path, "rb") as f:
    raw = zstandard.ZstdDecompressor().stream_reader(f).read()
  cs, cc, co, lp, rs, md, dm = [], [], [], [], [], [], []
  info = {"path": path}
  last_radar_md = 0
  try:
    for m in log.Event.read_multiple_bytes(raw):
      try:
        w = m.which()
        t = m.logMonoTime * 1e-9
        if w == "carState":
          c = m.carState
          cs.append((t, c.vEgo, c.aEgo, c.standstill, c.gasPressed, c.brakePressed))
        elif w == "carControl":
          c = m.carControl
          cc.append((t, c.longActive, c.actuators.accel, int(c.actuators.longControlState.raw)))
        elif w == "carOutput":
          co.append((t, m.carOutput.actuatorsOutput.accel))
        elif w == "longitudinalPlan":
          p = m.longitudinalPlan
          lp.append((t, p.aTarget, p.shouldStop, str(p.longitudinalPlanSource), p.modelMonoTime * 1e-9, last_radar_md * 1e-9))
        elif w == "radarState":
          r = m.radarState
          last_radar_md = r.mdMonoTime
          ld = r.leadOne
          rs.append((t, _g(ld, "present", None) if _g(ld, "present", None) is not None else ld.status, ld.radar, ld.dRel, ld.vRel, ld.vLead, ld.vLeadK, ld.aLeadK))
        elif w == "modelV2":
          v = m.modelV2
          md.append((t, v.modelExecutionTime * 1e3, _g(v, "gpuExecutionTime") * 1e3))
        elif w == "driverStateV2":
          dm.append((t, m.driverStateV2.modelExecutionTime * 1e3))
        elif w == "carParams":
          info["delay"] = m.carParams.longitudinalActuatorDelay
        elif w in ("logMessage", "errorLogMessage"):
          if "humanlike Toyota" in getattr(m, w):
            info["hl_installed"] = True
        elif w == "initData":
          info["commit"] = m.initData.gitCommit[:7]
          info["branch"] = m.initData.gitBranch
      except Exception:
        continue
  except Exception:
    pass
  arr = lambda x, n: np.array(x, dtype=object if n == "lp" else float) if len(x) else np.zeros((0, 8))
  return info, {"cs": arr(cs, "cs"), "cc": arr(cc, "cc"), "co": arr(co, "co"), "lp": arr(lp, "lp"),
                "rs": arr(rs, "rs"), "md": arr(md, "md"), "dm": arr(dm, "dm")}


def hold(t_src, x_src, t):
  """value of the latest sample at or before t"""
  if len(t_src) == 0:
    return np.full(len(t), np.nan)
  i = np.clip(np.searchsorted(t_src, t, side="right") - 1, 0, len(t_src) - 1)
  out = np.asarray(x_src, float)[i]
  out[t < t_src[0]] = np.nan
  return out


def grid(d):
  cs, cc, co = d["cs"], d["cc"], d["co"]
  if len(cs) < 500 or len(cc) < 100 or len(co) < 100:
    return None
  t = np.arange(cs[0, 0], cs[-1, 0], DT)
  g = {"t": t}
  for i, k in enumerate(["v", "a_ego", "standstill", "gas", "brake"], 1):
    g[k] = hold(cs[:, 0], cs[:, i], t)
  g["long_active"] = hold(cc[:, 0], cc[:, 1], t)
  g["req"] = hold(cc[:, 0], cc[:, 2], t)          # longcontrol output (what the planner asked for)
  g["lcs"] = hold(cc[:, 0], cc[:, 3], t)
  g["sent"] = hold(co[:, 0], co[:, 1], t)          # what the Toyota CarController sent to the PCM
  # actual accel: centered derivative of vEgo (aEgo is filtered and ~0.1 s late)
  n = 10
  a = np.full(len(t), np.nan)
  a[n:-n] = (g["v"][2 * n:] - g["v"][:-2 * n]) / (2 * n * DT)
  g["a_act"] = a
  g["ok"] = (g["long_active"] > 0.5) & (g["gas"] < 0.5) & (g["brake"] < 0.5)
  return g


def m_delay(G):
  """0.30 s delay (daa2e75): shift between the sent command and the actual accel below 40 km/h."""
  shifts = np.arange(0, 0.81, 0.02)
  num, den1, den2 = np.zeros(len(shifts)), np.zeros(len(shifts)), np.zeros(len(shifts))
  cnt = 0
  for g in G:
    for j, s in enumerate(shifts):
      k = int(round(s / DT))
      x = g["sent"][:len(g["t"]) - k] if k else g["sent"]
      y = g["a_act"][k:]
      m = g["ok"][:len(x)] & (g["v"][:len(x)] < LOW_V) & (g["v"][:len(x)] > 0.5) & np.isfinite(x) & np.isfinite(y)
      if j == 0:
        cnt += m.sum()
      xm, ym = x[m] - np.mean(x[m]) if m.any() else x[m], y[m] - np.mean(y[m]) if m.any() else y[m]
      num[j] += np.sum(xm * ym)
      den1[j] += np.sum(xm * xm)
      den2[j] += np.sum(ym * ym)
  if cnt < 1000:
    return {"delay_s": None, "n_s": cnt * DT}
  corr = num / np.sqrt(den1 * den2 + 1e-9)
  return {"delay_s": float(shifts[np.argmax(corr)]), "corr": float(corr.max()), "n_s": round(cnt * DT)}


def m_ff_ratio(G):
  """5~20 km/h feedforward comp (58233a4). act/req: actual accel 0.4 s later / planner request (~1.0 is the goal;
  B before the fix 1.20~1.33). act/sent: the same against what was sent to the PCM, i.e. the car's own gain, which the
  fix does not change. Only while request > 0.3."""
  bins = [(5, 10), (10, 15), (15, 20), (20, 30), (30, 40)]
  out = {}
  k = int(0.4 / DT)
  for lo, hi in bins:
    r_req, r_sent = [], []
    for g in G:
      req, sent, y = g["req"][:-k], g["sent"][:-k], g["a_act"][k:]
      v = g["v"][:-k] * 3.6
      m = g["ok"][:-k] & (v >= lo) & (v < hi) & (req > 0.3) & (sent > 0.1) & np.isfinite(y)
      r_req.append(y[m] / req[m])
      r_sent.append(y[m] / sent[m])
    r_req, r_sent = np.concatenate(r_req), np.concatenate(r_sent)
    med = lambda r: round(float(np.median(r)), 2) if len(r) > 50 else None
    out[f"{lo}-{hi} act/req act/sent n"] = (med(r_req), med(r_sent), len(r_req))
  return out


def launches(g):
  """indices of (request, brake released, moving) for each engaged start from standstill"""
  ev = []
  st = g["standstill"] > 0.5
  moving = np.nonzero(st[:-1] & ~st[1:])[0] + 1
  for i in moving:
    if not g["ok"][i]:
      continue
    j = i
    while j > 0 and st[j - 1] and g["req"][j - 1] > 0.05:
      j -= 1
    if j == i or i - j > 500:
      continue
    k = j
    while k < i + 300 and k < len(g["t"]) - 1 and g["sent"][k] < 0.:
      k += 1
    mv = i
    while mv < len(g["t"]) - 1 and g["v"][mv] < 0.3 and mv < i + 300:
      mv += 1
    ev.append((j, k, mv))
  return ev


def m_launch(G):
  """start: brake release (96a74b1), standstill integral (292b31d), overshoot then brake (58233a4)."""
  rel, mov, peak, ovs, off = [], [], [], 0, []
  n = 0
  for g in G:
    st = (g["standstill"] > 0.5) & g["ok"]
    off.append((g["sent"] - g["req"])[st & (g["req"] < -0.1)])  # PID/integral offset while held
    for j, k, mv in launches(g):
      n += 1
      rel.append((k - j) * DT)
      mov.append((mv - j) * DT)
      w = slice(mv, min(mv + int(6 / DT), len(g["t"])))
      a = g["a_act"][w]
      a = a[np.isfinite(a)]
      if len(a):
        peak.append(a.max())
        ip = int(np.argmax(a))
        if a.max() > 0.8 and (a[ip:] < -1.0).any() and g["v"][w].min() > 0.3:
          ovs += 1
  off = np.concatenate(off) if off else np.zeros(0)
  q = lambda x: [round(float(v), 2) for v in np.percentile(x, [10, 50, 90])] if len(x) else None
  return {"n": n, "release_s": q(rel), "req_to_move_s": q(mov), "peak_accel": q(peak),
          "overshoot_then_brake": ovs, "held_offset_p50": round(float(np.median(off)), 2) if len(off) else None}


def m_follow(D, G):
  """stop distance and time headway (for MPC vs model, not a humanlike commit)."""
  stop_d, hw = [], []
  for d, g in zip(D, G, strict=True):
    rs = d["rs"]
    if len(rs) == 0:
      continue
    t = rs[:, 0]
    v = hold(g["t"], g["v"], t)
    ok = hold(g["t"], g["ok"], t) > 0.5
    lead = rs[:, 1] > 0.5
    stop_d.append(rs[ok & lead & (v < 0.05) & (rs[:, 6] < 0.3), 3])
    m = ok & lead & (v > 3) & (np.abs(rs[:, 4]) < 0.5)
    hw.append(np.c_[v[m] * 3.6, rs[m, 3] / v[m]])
  stop_d = np.concatenate(stop_d) if stop_d else np.zeros(0)
  hw = np.concatenate(hw) if hw else np.zeros((0, 2))
  out = {"stop_dist_p50": round(float(np.median(stop_d)), 2) if len(stop_d) else None}
  for lo, hi in [(10, 30), (30, 60), (60, 200)]:
    s = hw[(hw[:, 0] >= lo) & (hw[:, 0] < hi), 1]
    out[f"headway_{lo}-{hi}"] = round(float(np.median(s)), 2) if len(s) > 20 else None
  return out


def m_source(D, G):
  """share of each plan source (model / MPC lead / cruise) while engaged, all speeds and below 30 km/h."""
  allc, lowc = Counter(), Counter()
  for d, g in zip(D, G, strict=True):
    lp = d["lp"]
    if len(lp) == 0:
      continue
    t = lp[:, 0].astype(float)
    ok = hold(g["t"], g["ok"], t) > 0.5
    v = hold(g["t"], g["v"], t)
    for s, o, vv in zip(lp[:, 3], ok, v, strict=True):
      if o:
        allc[s] += 1
        if vv < 30 / 3.6:
          lowc[s] += 1
  pct = lambda c: {k: round(100 * x / max(sum(c.values()), 1), 1) for k, x in c.most_common()}
  return {"all": pct(allc), "<30kmh": pct(lowc)}


def m_sched(D):
  """plannerd waits for radar (ac7329a), driver monitoring GPU priority (e2ba916)."""
  this, lat, mdx, dmx = [], [], [], []
  for d in D:
    lp = d["lp"]
    if len(lp):
      this.append(lp[:, 5].astype(float) >= lp[:, 4].astype(float) - 1e-6)
      lat.append((lp[:, 0].astype(float) - lp[:, 4].astype(float)) * 1e3)
    if len(d["md"]):
      mdx.append(d["md"][:, 1])
    if len(d["dm"]):
      dmx.append(d["dm"][:, 1])
  q = lambda x: [round(float(v), 1) for v in np.percentile(np.concatenate(x), [50, 90, 99])] if x else None
  return {"plan_uses_this_cycle_radar": round(float(np.concatenate(this).mean()), 3) if this else None,
          "model_to_plan_ms": q(lat), "model_exec_ms": q(mdx), "dm_exec_ms": q(dmx)}


def m_radar(D, G):
  """lead accel KF (c7307ab): lead braking detection lag below 54 km/h, fake accel of a stopped lead."""
  lags, miss, fake, stopped = [], 0, 0, 0
  for d, g in zip(D, G, strict=True):
    rs = d["rs"]
    if len(rs) < 100:
      continue
    t = rs[:, 0]
    v_ego = hold(g["t"], g["v"], t)
    radar = (rs[:, 1] > 0.5) & (rs[:, 2] > 0.5)
    vl, vlk, al = rs[:, 5], rs[:, 6], rs[:, 7]
    # reference lead accel: centered derivative of raw vLead over +-0.25 s, smoothed
    k = 5
    ref = np.full(len(t), np.nan)
    ref[k:-k] = (vl[2 * k:] - vl[:-2 * k]) / (t[2 * k:] - t[:-2 * k])
    ref = np.convolve(np.nan_to_num(ref), np.ones(5) / 5, mode="same")
    i = 1
    while i < len(t) - 40:
      if radar[i] and v_ego[i] < 15 and vl[i] > 1.2 and ref[i] < -0.8 <= ref[i - 1] and radar[i:i + 40].all():
        hit = np.nonzero(al[i - 10:i + 40] < -0.8)[0]
        if len(hit):
          lags.append((hit[0] - 10) * 0.05)
        else:
          miss += 1
        i += 40
      else:
        i += 1
    st = radar & (vlk < 0.3) & (vl < 0.5)
    stopped += st.sum()
    fake += (st & (np.abs(al) > 0.3)).sum()
  return {"lead_brake_events": len(lags) + miss, "missed_2s": miss,
          "detect_lag_s_p50": round(float(np.median(lags)), 2) if lags else None,
          "stopped_lead_fake_accel_pct": round(100 * fake / max(stopped, 1), 2)}


def run_group(cereal_dir, routes, procs):
  paths = [p for r in routes for p in find_rlogs(r)]
  if not paths:
    sys.exit(f"no rlog.zst under {routes}")
  with Pool(procs) as pool:
    res = pool.map(read_segment, [(cereal_dir, p) for p in paths])
  D, G, infos = [], [], []
  for info, d in res:
    g = grid(d)
    if g is not None and g["ok"].any():
      D.append(d)
      G.append(g)
      infos.append(info)
  meta = {"segments": f"{len(G)}/{len(paths)}",
          "engaged_min": round(sum(g["ok"].sum() for g in G) * DT / 60, 1),
          "commits": dict(Counter(i.get("commit", "?") for i in infos)),
          "delay_param": sorted({round(i["delay"], 2) for i in infos if "delay" in i}),
          "toyota_hooks_logged": sum(bool(i.get("hl_installed")) for i in infos)}
  return {"meta": meta, "delay (daa2e75)": m_delay(G), "accel ratio 0.4s later (58233a4)": m_ff_ratio(G),
          "launch (96a74b1 292b31d 58233a4)": m_launch(G), "follow": m_follow(D, G), "plan source": m_source(D, G),
          "scheduling (ac7329a e2ba916)": m_sched(D), "lead accel (c7307ab)": m_radar(D, G)}


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--group", nargs="+", action="append", metavar=("NAME CEREAL_DIR", "ROUTE"), required=True)
  ap.add_argument("-j", type=int, default=6)
  a = ap.parse_args()
  results = {}
  for grp in a.group:
    if len(grp) < 3:
      sys.exit("--group NAME CEREAL_DIR ROUTE [ROUTE ...]")
    results[grp[0]] = run_group(grp[1], grp[2:], a.j)
  names = list(results)
  for sec in results[names[0]]:
    print(f"\n== {sec}")
    keys = list(dict.fromkeys(k for n in names for k in results[n][sec]))
    for k in keys:
      print(f"  {k:28s}" + "".join(f" | {n}: {results[n][sec].get(k)}" for n in names))


if __name__ == "__main__":
  main()
