from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.lead_brake import LeadBrake, A_CAP_MAX, A_CAP_MIN


def radar(d=10., v_lead=5., a=-2.):
  return SimpleNamespace(present=True, radar=True, dRel=d, vLead=v_lead, aLeadK=a)


def model(x=10., a=-2., prob=0.9):
  return SimpleNamespace(prob=prob, x=[x], a=[a])


def run(lb, n, a_target=0.2, v=6., lead=None, ml=None):
  out = a_target
  for _ in range(n):
    out = lb.update(a_target, v, lead, ml, 1.0, 4.0)
  return out


class TestLeadBrake:
  def test_both_agree_brakes(self):
    lb = LeadBrake()
    out = run(lb, 5, lead=radar(), ml=model())
    assert A_CAP_MAX <= out <= A_CAP_MIN
    assert lb.active

  def test_radar_only_no_brake(self):
    lb = LeadBrake()
    assert run(lb, 10, lead=radar(a=-3.), ml=model(a=0.)) == 0.2

  def test_model_only_no_brake(self):
    lb = LeadBrake()
    assert run(lb, 10, lead=radar(a=0.), ml=model(a=-3.)) == 0.2

  def test_single_radar_spike_ignored(self):
    lb = LeadBrake()
    run(lb, 5, lead=radar(a=0.), ml=model(a=-2.))
    assert run(lb, 1, lead=radar(a=-3.), ml=model(a=-2.)) == 0.2

  def test_different_object_ignored(self):
    lb = LeadBrake()
    assert run(lb, 10, lead=radar(d=10.), ml=model(x=25.)) == 0.2

  def test_never_eases_braking(self):
    lb = LeadBrake()
    assert run(lb, 5, a_target=-2.0, lead=radar(), ml=model()) == -2.0

  def test_release_is_gradual(self):
    lb = LeadBrake()
    braked = run(lb, 5, lead=radar(), ml=model())
    after = run(lb, 1, lead=radar(a=0.), ml=model(a=0.))
    assert braked < after < braked + 0.1
    assert run(lb, 60, lead=radar(a=0.), ml=model(a=0.)) == 0.2

  def test_stopped_lead_left_alone(self):
    lb = LeadBrake()
    assert run(lb, 10, lead=radar(v_lead=0.5), ml=model()) == 0.2
