import json

import numpy as np

import make_golden
import sync_params
from thermalcore.params import REPO


def test_golden_files_are_reproducible():
    for case in make_golden.CASES:
        stored = json.loads((REPO / "testdata" / "golden" / f"{case['name']}.json").read_text())
        fresh = make_golden.run(case)
        assert np.array_equal(np.array(stored["records"]), np.array(fresh["records"])), case["name"]


def test_params_js_in_sync():
    assert sync_params.TARGET.read_text(encoding="utf-8") == sync_params.render()
