from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.longitudinal_planner import radar_follow_e2e


def lead(d=20., v=12., vrel=0., a=0., present=True, radar=True):
  return NS(present=present, radar=radar, dRel=d, vLead=v, vRel=vrel, aLeadK=a)


def test_raises_mild_model_braking_towards_mpc():
  assert radar_follow_e2e(-0.3, 0.2, 12., lead(), 0.) == 0.2
  assert abs(radar_follow_e2e(-0.4, 0.4, 12., lead(), 0.) - 0.1) < 1e-9  # at most +0.5


def test_keeps_model_braking_otherwise():
  assert radar_follow_e2e(-0.8, 0.2, 12., lead(), 0.) == -0.8          # real model braking
  assert radar_follow_e2e(-0.3, 0.2, 12., lead(), -0.2) == -0.3        # slowing for a curve
  assert radar_follow_e2e(-0.3, 0.2, 12., lead(a=-1.0), 0.) == -0.3    # lead braking
  assert radar_follow_e2e(-0.3, 0.2, 12., lead(vrel=-2.0), 0.) == -0.3  # closing fast
  assert radar_follow_e2e(-0.3, 0.2, 12., lead(v=1.0), 0.) == -0.3     # stopping lead
  assert radar_follow_e2e(-0.3, 0.2, 2., lead(), 0.) == -0.3           # low speed
  assert radar_follow_e2e(-0.3, 0.2, 12., lead(radar=False), 0.) == -0.3
  assert radar_follow_e2e(0.3, 0.2, 12., lead(), 0.) == 0.3            # model already above the MPC
