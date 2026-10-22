"""Layout store (multiple named layouts) and its HTTP API. Software only: no ROS graph, no hardware."""
import asyncio
import json
import os
import types

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from piper_dashboard import server as S


def lay(name, pid="robot"):
    return {"schema": 1, "name": name, "panels": [{"id": pid, "x": 0, "y": 0, "w": 4, "h": 4}]}


def test_validate_normalises_name_and_bounds():
    v = S.validate_layout({"schema": 1, "name": "  My   view ", "panels": [{"id": "robot", "x": 99, "y": -5, "w": 99, "h": 0}]})
    assert v["name"] == "My view"
    p = v["panels"][0]
    assert (p["x"], p["w"]) == (0, 12) and p["y"] == 0 and p["h"] == 1


@pytest.mark.parametrize("bad", [None, [], {"schema": 2, "panels": []}, {"schema": 1, "panels": []},
                                 {"schema": 1, "panels": [{"id": "BAD ID", "x": 0, "y": 0, "w": 1, "h": 1}]}])
def test_validate_rejects(bad):
    with pytest.raises(ValueError):
        S.validate_layout(bad)


def test_blank_name_defaults():
    assert S.validate_layout({"schema": 1, "name": "   ", "panels": lay("x")["panels"]})["name"] == "My layout"


def test_upsert_same_name_updates_new_name_appends():
    a = S.validate_layout(lay("Alpha"))
    b = S.validate_layout(lay("Beta"))
    out = S.upsert_layout([a, b], S.validate_layout(lay("alpha", pid="logs")))
    assert [l["name"] for l in out] == ["alpha", "Beta"]          # updated in place, order kept
    assert out[0]["panels"][0]["id"] == "logs"
    out = S.upsert_layout(out, S.validate_layout(lay("Gamma")))
    assert [l["name"] for l in out] == ["alpha", "Beta", "Gamma"]


def test_upsert_limit():
    many = [S.validate_layout(lay(f"L{i}")) for i in range(S.MAX_LAYOUTS)]
    with pytest.raises(ValueError):
        S.upsert_layout(many, S.validate_layout(lay("one too many")))
    assert len(S.upsert_layout(many, S.validate_layout(lay("l3")))) == S.MAX_LAYOUTS  # updating is still fine


def test_write_read_roundtrip_and_backup(tmp_path):
    p = str(tmp_path / "layouts.json")
    S.write_layouts(p, [S.validate_layout(lay("A"))])
    S.write_layouts(p, [S.validate_layout(lay("A")), S.validate_layout(lay("B"))])
    assert [l["name"] for l in S.read_layouts(p)] == ["A", "B"]
    assert os.path.exists(p + ".bak") and not os.path.exists(p + ".tmp")


def test_legacy_single_layout_is_migrated(tmp_path):
    legacy = tmp_path / "layout.json"
    legacy.write_text(json.dumps(S.validate_layout(lay("Old one"))))
    assert [l["name"] for l in S.read_layouts(str(tmp_path / "layouts.json"), str(legacy))] == ["Old one"]


def test_corrupt_file_raises_and_is_left_alone(tmp_path):
    p = tmp_path / "layouts.json"
    p.write_text("{not json")
    with pytest.raises(ValueError):
        S.read_layouts(str(p))
    assert p.read_text() == "{not json"


def test_invalid_and_duplicate_entries_are_skipped(tmp_path):
    p = tmp_path / "layouts.json"
    p.write_text(json.dumps({"layouts": [lay("A"), {"schema": 1, "name": "bad", "panels": []}, lay("a"), lay("B")]}))
    assert [l["name"] for l in S.read_layouts(str(p))] == ["A", "B"]


def _client(tmp_path):
    args = types.SimpleNamespace(layouts_path=str(tmp_path / "layouts.json"), layout_path=str(tmp_path / "layout.json"))
    stub = types.SimpleNamespace(args=args)
    app = web.Application()
    for method, fn in (("GET", S.Dashboard.layouts_get), ("POST", S.Dashboard.layouts_post), ("DELETE", S.Dashboard.layouts_delete)):
        app.router.add_route(method, "/api/layouts", (lambda f: lambda req: f(stub, req))(fn))
    return TestClient(TestServer(app))


def test_http_api_flow(tmp_path):
    async def run():
        async with _client(tmp_path) as c:
            assert (await (await c.get("/api/layouts")).json())["layouts"] == []
            r = await (await c.post("/api/layouts", json=lay("Demo"))).json()
            assert r["ok"] and [l["name"] for l in r["layouts"]] == ["Demo"]
            r = await (await c.post("/api/layouts", json=lay("Operator"))).json()
            assert [l["name"] for l in r["layouts"]] == ["Demo", "Operator"]       # new name -> a new layout
            r = await (await c.post("/api/layouts", json=lay("demo", pid="logs"))).json()
            assert [l["name"] for l in r["layouts"]] == ["demo", "Operator"]       # same name -> update
            bad = await c.post("/api/layouts", json={"schema": 1, "name": "x", "panels": []})
            assert bad.status == 400 and not (await bad.json())["ok"]
            r = await (await c.delete("/api/layouts", params={"name": "OPERATOR"})).json()
            assert r["ok"] and [l["name"] for l in r["layouts"]] == ["demo"]
            miss = await c.delete("/api/layouts", params={"name": "nope"})
            assert miss.status == 400
    asyncio.run(run())


def test_http_get_reports_corrupt_file(tmp_path):
    (tmp_path / "layouts.json").write_text("garbage")

    async def run():
        async with _client(tmp_path) as c:
            j = await (await c.get("/api/layouts")).json()
            assert j["layouts"] == [] and "unreadable" in j["error"]
    asyncio.run(run())


def test_arcv_key_whitelist():
    assert "q" not in S.ARCV_KEYS and "e" not in S.ARCV_KEYS      # no quit / fault-injection from the browser
    assert set("cwhfat0123456") == S.ARCV_KEYS
