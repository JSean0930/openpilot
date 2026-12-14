import threading
import time

import cereal.messaging as messaging
from openpilot.selfdrive.controls.plannerd import radar_is_stale, wait_for_radar

SERVICES = ['carControl', 'carState', 'controlsState', 'liveParameters', 'radarState', 'modelV2', 'selfdriveState']
FAST = ['carControl', 'carState', 'controlsState', 'selfdriveState']


class Env:
  def __init__(self):
    self.pm = messaging.PubMaster(SERVICES)
    self.sm = messaging.SubMaster(SERVICES, poll='modelV2')
    self.poller = messaging.Poller()
    self.poller.registerSocket(self.sm.sock['radarState'])

  def send(self, s, t=None, **fields):
    msg = messaging.new_message(s, valid=True)
    for k, v in fields.items():
      setattr(getattr(msg, s), k, v)
    self.pm.send(s, msg)
    return msg.logMonoTime

  def radar(self, model_t, d_rel=10.):
    msg = messaging.new_message('radarState', valid=True)
    msg.radarState.mdMonoTime = model_t
    msg.radarState.leadOne.dRel = d_rel
    self.pm.send('radarState', msg)

  def cycle(self, radar_delay=0.002, wait=True):
    """一拍：高頻訊息 → modelV2 → radard 晚 radar_delay 秒算完（None 為沒有發）。"""
    for s in FAST:
      self.send(s)
    self.send('liveParameters')
    t = self.send('modelV2')
    th = None
    if radar_delay is not None:
      th = threading.Timer(radar_delay, self.radar, (t,))
      th.start()
    self.sm.update(100)
    assert self.sm.updated['modelV2']
    # 等待期間又來一筆 carState，不可以被多收
    self.send('carState')
    ok = wait_for_radar(self.sm, self.poller, 40) if wait else not radar_is_stale(self.sm)
    if th is not None:
      th.join()
    return ok


def test_uses_radar_of_this_cycle():
  env = Env()
  env.cycle()
  for _ in range(5):
    frame = env.sm.frame
    assert env.cycle()
    assert env.sm['radarState'].mdMonoTime == env.sm.logMonoTime['modelV2']
    assert env.sm.frame == frame + 1     # LDW 用 frame 計時，不可以多跳
    assert env.sm.updated['modelV2'] and env.sm.updated['radarState']


def test_without_wait_radar_is_one_cycle_old():
  env = Env()
  env.cycle()
  assert not any(env.cycle(wait=False) for _ in range(5))


def test_no_wait_when_radar_already_there():
  env = Env()
  env.cycle()
  t = env.send('modelV2')
  env.radar(t)
  env.sm.update(100)
  st = time.monotonic()
  assert wait_for_radar(env.sm, env.poller, 1000)
  assert time.monotonic() - st < 0.1


def test_timeout_keeps_last_radar():
  env = Env()
  for _ in range(3):
    env.cycle()
  env.radar(env.sm.logMonoTime['modelV2'], d_rel=7.)
  env.sm.update(0)
  st = time.monotonic()
  assert not env.cycle(radar_delay=None)
  assert time.monotonic() - st < 0.5
  assert env.sm['radarState'].leadOne.dRel == 7.


def test_dead_radar_does_not_block():
  env = Env()
  env.cycle()
  env.sm.alive['radarState'] = False
  env.sm.logMonoTime['modelV2'] += 1
  st = time.monotonic()
  assert not wait_for_radar(env.sm, env.poller, 1000)
  assert time.monotonic() - st < 0.1


def test_frequency_checks_stay_valid():
  env = Env()
  for _ in range(40):
    st = time.monotonic()
    env.cycle()
    time.sleep(max(0., 0.05 - (time.monotonic() - st)))
  assert env.sm.all_checks(['carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2'])
