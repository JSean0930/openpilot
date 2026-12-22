from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.jam_launch import JamLaunch, A_MAX


def lead(d=10., v=5., a=0., present=True, radar=True):
  return NS(present=present, radar=radar, dRel=d, vLead=v, aLeadK=a)


def run(a_target, v_ego, l, n=40, **kw):
  j = JamLaunch()
  out = None
  for _ in range(n):
    out = j.update(a_target, v_ego, l, 0.9, 4.0, **kw)
  return out


def test_eases_off_at_the_lead_speed():
  assert run(1.2, 5.0, lead(d=9.0, v=5.0)) < 0.2


def test_follows_an_accelerating_lead():
  assert run(1.2, 4.0, lead(d=9.0, v=6.0, a=1.0)) >= 1.2 - 1e-6


def test_never_brakes_and_leaves_launch_and_speed_alone():
  assert run(-0.8, 5.0, lead(d=9.0, v=5.0)) == -0.8
  assert run(1.2, 5.0, lead(d=9.0, v=5.0), launching=True) == 1.2
  assert run(1.2, 12.0, lead(d=9.0, v=12.0)) == 1.2
  assert run(1.2, 5.0, lead(d=9.0, v=5.0, radar=False)) == 1.2


def test_cap_falls_with_a_jerk_limit():
  j = JamLaunch()
  j.update(1.2, 5.0, lead(d=30.5), 0.9, 4.0)   # no lead in range: cap at A_MAX
  out = j.update(1.2, 5.0, lead(d=9.0, v=5.0), 0.9, 4.0)
  assert out >= min(1.2, A_MAX) - 2.0 * 0.05 - 1e-6
