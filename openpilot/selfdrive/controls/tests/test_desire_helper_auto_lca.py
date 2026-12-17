from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LANE_CHANGE_SPEED_MIN


def cs(left=False, right=False, v=LANE_CHANGE_SPEED_MIN + 5, lbsm=False, rbsm=False):
  return SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right, steeringPressed=False, steeringTorque=0.,
                         leftBlindspot=lbsm, rightBlindspot=rbsm)


def run(dh, carstate, seconds, lane_change_prob=0.5):
  for _ in range(round(seconds / DT_MDL)):
    dh.update(carstate, True, lane_change_prob)


class TestAutoLaneChange:
  def test_disabled_by_default(self):
    dh = DesireHelper()
    run(dh, cs(left=True), 5.)
    assert dh.lane_change_state == LaneChangeState.preLaneChange

  def test_starts_after_delay(self):
    dh = DesireHelper(dp_lat_lca_auto_sec=1.)
    run(dh, cs(left=True), 0.8)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    run(dh, cs(left=True), 0.3)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting

  def test_waits_for_blindspot(self):
    dh = DesireHelper(dp_lat_lca_auto_sec=1.)
    run(dh, cs(left=True, lbsm=True), 3.)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    run(dh, cs(left=True), 0.8)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    run(dh, cs(left=True), 0.3)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting

  def test_no_second_change_without_rearm(self):
    dh = DesireHelper(dp_lat_lca_auto_sec=1.)
    run(dh, cs(left=True), 1.2)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    # lane change finishes with the blinker still on
    run(dh, cs(left=True), 1.0, lane_change_prob=0.)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    run(dh, cs(left=True), 3.)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    # re-arm by flicking the signal
    run(dh, cs(), 0.2)
    run(dh, cs(left=True), 1.2)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting

  def test_no_delay(self):
    dh = DesireHelper(dp_lat_lca_auto_sec=0.)
    run(dh, cs(left=True), 2 * DT_MDL)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting

  def test_no_delay_waits_for_blindspot(self):
    dh = DesireHelper(dp_lat_lca_auto_sec=0.)
    run(dh, cs(right=True, rbsm=True), 2.)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    run(dh, cs(right=True), 2 * DT_MDL)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting

  def test_below_speed(self):
    dh = DesireHelper(dp_lat_lca_auto_sec=1.)
    run(dh, cs(left=True, v=LANE_CHANGE_SPEED_MIN - 1), 3.)
    assert dh.lane_change_state == LaneChangeState.off
