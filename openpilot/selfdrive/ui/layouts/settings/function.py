# dp - Function panel: every feature this fork adds lives here, so they are easy to find and manage.
from openpilot.common.params import Params
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import multiple_button_item
from openpilot.system.ui.widgets.scroller_tici import Scroller

DESCRIPTIONS = {
  "dp_lat_lca_auto_sec": tr_noop(
    "Change lanes automatically after the turn signal has been on for the chosen time (0s = right away), without nudging the wheel. " +
    "Waits while the blindspot monitor sees a vehicle. Above 20 mph (32 km/h) only. " +
    "After a lane change, flick the signal again to change once more. Applies the next time the car is turned on."
  ),
}

LCA_AUTO_SEC_OPTIONS = (-1., 0., 1., 2., 3.)  # -1 = off, 0 = no delay


class FunctionLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()

    self._lca_auto_setting = multiple_button_item(
      lambda: tr("Auto Lane Change"),
      lambda: tr(DESCRIPTIONS["dp_lat_lca_auto_sec"]),
      buttons=[lambda: tr("Off"), "0s", "1s", "2s", "3s"],
      button_width=170,
      callback=self._set_lca_auto_sec,
      selected_index=self._lca_auto_index(),
      icon="warning.png",
    )

    self._scroller = Scroller([
      self._lca_auto_setting,
    ], line_separator=True, spacing=0)

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._lca_auto_setting.action_item.set_selected_button(self._lca_auto_index())

  def _render(self, rect):
    self._scroller.render(rect)

  def _lca_auto_index(self) -> int:
    sec = self._params.get("dp_lat_lca_auto_sec", return_default=True)
    sec = -1. if sec is None else sec
    return min(range(len(LCA_AUTO_SEC_OPTIONS)), key=lambda i: abs(LCA_AUTO_SEC_OPTIONS[i] - sec))

  def _set_lca_auto_sec(self, button_index: int):
    self._params.put("dp_lat_lca_auto_sec", LCA_AUTO_SEC_OPTIONS[button_index], block=True)
