"""Open-loop replay of LongitudinalPlanner over logged 1.0 rlogs.
usage: replay.py <repo_checkout_with_built_solver> out.npy rlog.zst...
columns: t, vEgo, standstill, output_a_target, should_stop, mpc_source, a_mpc, lead present, radar, dRel, vLead, vRel,
         logged longControlState, launch_follow active, t_follow, logged aTarget"""
import sys, types, numpy as np, zstandard
R = sys.argv[1]; OUT = sys.argv[2]
import os
sys.path[:0] = [R, os.path.realpath(os.path.join(R, 'opendbc_repo')), os.path.dirname(os.path.abspath(__file__))]
import stubs  # noqa
import capnp
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, CONTROL_N
from openpilot.selfdrive.modeld.constants import ModelConstants
class SM(dict):
  def __init__(self): super().__init__(); self.logMonoTime = {}
SERV = ['carState','selfdriveState','controlsState','modelV2','radarState','vehicleParameters']
rows = []
for p in sys.argv[3:]:
  sm = SM(); planner = None; CP = None; last_at = np.nan
  raw = zstandard.ZstdDecompressor().stream_reader(open(p,'rb')).read()
  for m in log.Event.read_multiple_bytes(raw):
    w = m.which()
    if w == 'carParams':
      c = m.carParams; CP = types.SimpleNamespace(openpilotLongitudinalControl=c.openpilotLongitudinalControl, longitudinalActuatorDelay=0.3)
    elif w == 'longitudinalPlan':
      last_at = m.longitudinalPlan.aTarget
    elif w in SERV:
      sm[w] = getattr(m, w); sm.logMonoTime[w] = m.logMonoTime
      if w == 'modelV2' and all(s in sm for s in SERV):
        if planner is None:
          CP = CP or types.SimpleNamespace(openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.3)
          planner = LongitudinalPlanner(CP)
        planner.update(sm)
        a_mpc = get_accel_from_plan(planner.v_desired_trajectory, planner.a_desired_trajectory, ModelConstants.T_IDXS[:CONTROL_N], action_t=0.35)
        cs = sm['carState']; l = sm['radarState'].leadOne
        rows.append((m.logMonoTime*1e-9, cs.vEgo, cs.standstill, float(planner.output_a_target), planner.output_should_stop,
                     int(planner.mpc.source), a_mpc, l.present, l.radar, l.dRel, l.vLead, l.vRel,
                     sm['controlsState'].longControlState.raw, getattr(planner,'launch_follow',None) is not None and planner.launch_follow.active,
                     float(planner.mpc.t_follow) if getattr(planner.mpc,'t_follow',None) else 1.45, last_at))
np.save(OUT, np.array(rows, float))
print('rows', len(rows))
