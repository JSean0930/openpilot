from dragonpilot.settings import tr

ITEMS = [
  {
    "section": "Longitudinal",
    "key": "dp_lon_apm",
    "type": "toggle_item",
    "title": lambda: tr("Adaptive Personality Mode (APM)"),
    "description": lambda: tr("Adjusts personality by speed band (low <40 km/h, high >90 km/h). Aggressive: low Standard / mid Aggressive / high Relaxed. Standard: unchanged. Relaxed: low Relaxed / mid Aggressive / high Standard."),
    "condition": "openpilotLongitudinalControl",
    "flags": "PERSISTENT",
    "param_type": "BOOL",
    "default": "0",
  },
]
