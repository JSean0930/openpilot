import sys, types
def _stub(name, **attrs):
  m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m
class _Any:
  def __init__(self, *a, **k): pass
  def __getattr__(self, k): return _Any()
  def __call__(self, *a, **k): return _Any()
msg = _stub('openpilot.cereal.messaging', SubMaster=_Any, PubMaster=_Any, new_message=_Any(), log_from_bytes=_Any())
import openpilot.cereal as oc
oc.messaging = msg
_stub('openpilot.common.params', Params=_Any)
class _Log:
  def __getattr__(self, k): return lambda *a, **kw: None
_stub('openpilot.common.swaglog', cloudlog=_Log(), ForwardingHandler=_Any)
