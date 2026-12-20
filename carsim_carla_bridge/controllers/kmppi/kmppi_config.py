"""Thin re-export of chrono_bmw/kmppi_config.py (single source of truth)."""
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
_CANON = os.path.normpath(os.path.join(HERE, "..", "..", "chrono_bmw", "kmppi_config.py"))
_MOD_NAME = "_chrono_kmppi_config"
_mod = sys.modules.get(_MOD_NAME)
if _mod is None:
    _spec = importlib.util.spec_from_file_location(_MOD_NAME, _CANON)
    _mod = importlib.util.module_from_spec(_spec)
    sys.modules[_MOD_NAME] = _mod
    _spec.loader.exec_module(_mod)

IDENTIFIED_JSON = os.path.join(HERE, "bmw_e90_identified.json")
BicycleParams = _mod.BicycleParams
ChronoPlantConfig = _mod.ChronoPlantConfig
KMPPIConfig = _mod.KMPPIConfig
mathworks14dof_params = _mod.mathworks14dof_params
chrono_bmw_e90_params = _mod.chrono_bmw_e90_params
