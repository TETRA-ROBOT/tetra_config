import importlib.util
import pathlib

import numpy as np

_SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'trinary_map_relay.py'
_spec = importlib.util.spec_from_file_location('trinary_map_relay', _SCRIPT)
relay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(relay)


def test_thresholds_match_map_saver_defaults():
    values = np.array([-1, 0, 25, 26, 64, 65, 80, 100], dtype=np.int16)
    assert relay.to_trinary(values).tolist() == [-1, 0, 0, -1, -1, 100, 100, 100]


def test_custom_thresholds():
    values = np.array([10, 30, 50], dtype=np.int16)
    assert relay.to_trinary(values, free_max=30, occupied_min=50).tolist() == [0, 0, 100]
