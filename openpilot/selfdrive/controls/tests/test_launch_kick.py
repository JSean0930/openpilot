from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.launch_follow import LaunchFollow, KICK_A


def lead(d, v=0.0, a=0.0):
  return NS(present=True, radar=True, dRel=d, vLead=v, aLeadK=a)


def run(leaving_d):
  lf = LaunchFollow()
  for _ in range(20):
    lf.update(0.0, lead(4.0), -0.05, True, False, False)   # stopped behind a stopped lead
  outs = []
  for k in range(16):
    a, _ = lf.update(0.0, lead(4.0 + leaving_d * (k + 1) / 16, v=0.3, a=0.1), 0.0, False, True, False)
    outs.append(a)
  return lf, outs


def test_firm_first_request_when_lead_leaves():
  lf, outs = run(0.5)
  assert lf.active
  assert max(outs) >= KICK_A - 1e-6       # weak lead accel alone would give ~0.2


def test_no_kick_while_gap_barely_grows():
  _, outs = run(0.15)
  assert max(outs) < KICK_A - 0.3
