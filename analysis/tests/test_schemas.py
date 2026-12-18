"""Every parameter file validates against its schema (needs the optional jsonschema package)."""
import json

import pytest

from thermalcore.params import KINDS, REPO, load_all

jsonschema = pytest.importorskip("jsonschema")


@pytest.mark.parametrize("kind", KINDS)
def test_params_match_schema(kind):
    schema = json.loads((REPO / "spec" / "schemas" / f"{kind}.schema.json").read_text())
    for pid, params in load_all()[kind].items():
        jsonschema.validate(params, schema)
