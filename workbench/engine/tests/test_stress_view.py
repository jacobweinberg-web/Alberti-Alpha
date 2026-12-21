import json
from pathlib import Path

import pytest

from tcad.solid import analyze
from tcad.stress_view import render

STUDY = Path(__file__).parents[2] / "examples/solid_block/study.json"


def test_surface_keeps_owning_element_but_never_embeds_model_markup():
    data = json.loads(STUDY.read_text())
    data["provenance"]["geometry"] = "</script><script>alert(1)</script>"
    result = analyze(data)
    page = render(data, result)
    assert "alert(1)" not in page
    payload = json.loads(page.split('id="data">')[1].split("</script>")[0])
    assert len(payload["faces"]) == 36
    assert payload["stress"] == result["von_mises_mpa"]
    for a, b, c, owner in payload["faces"]:
        assert [i for i, cell in enumerate(data["tetrahedra"]) if {a,b,c} <= set(cell)] == [owner]
    result["von_mises_mpa"].pop()
    with pytest.raises(ValueError, match="sizes"):
        render(data, result)
