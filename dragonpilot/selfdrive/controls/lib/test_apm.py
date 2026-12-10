from cereal import log

from dragonpilot.selfdrive.controls.lib.apm import APM

P = log.LongitudinalPersonality
KPH = 1 / 3.6


def run(personality, speeds_kph):
  apm = APM()
  return [apm.get_personality(v * KPH, personality) for v in speeds_kph]


def test_aggressive_mapping():
  assert run(P.aggressive, [20]) == [P.standard]
  assert run(P.aggressive, [70]) == [P.aggressive]
  assert run(P.aggressive, [110]) == [P.relaxed]


def test_standard_never_changes():
  assert set(run(P.standard, [0, 20, 45, 70, 88, 110, 60, 10])) == {P.standard}


def test_relaxed_mapping():
  assert run(P.relaxed, [20]) == [P.relaxed]
  assert run(P.relaxed, [70]) == [P.aggressive]
  assert run(P.relaxed, [110]) == [P.standard]


def test_low_band_hysteresis():
  # 30 → 45（仍在低速區）→ 55（離開）→ 45（未低於 40，仍是中速）→ 35（回低速）
  assert run(P.aggressive, [30, 45, 55, 45, 35]) == [P.standard, P.standard, P.aggressive, P.aggressive, P.standard]


def test_high_band_hysteresis():
  # 80 → 95（進高速）→ 87（未低於 85，仍高速）→ 83（離開）→ 88（未高於 90，仍中速）
  assert run(P.relaxed, [80, 95, 87, 83, 88]) == [P.aggressive, P.standard, P.standard, P.aggressive, P.aggressive]


def test_hard_brake_from_highway_to_low():
  assert run(P.aggressive, [100, 30]) == [P.relaxed, P.standard]
