import base64
import importlib.util
import json
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np
import pytest
from rcs_webxr import _examples, protocol
from rcs_webxr.protocol import ProtocolError, decode, encode
from rcs_webxr.types import MeshAsset, TextureAsset

PROTOCOL_DIR = Path(__file__).resolve().parents[1] / "protocol"
FIXTURES = PROTOCOL_DIR / "fixtures"
GENERATE_PY = PROTOCOL_DIR / "generate.py"


@pytest.fixture(scope="module")
def generate() -> ModuleType:
    spec = importlib.util.spec_from_file_location("rcs_webxr_protocol_generate", GENERATE_PY)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _index() -> list[dict[str, Any]]:
    return json.loads((FIXTURES / "index.json").read_text())["messages"]


def _invalid() -> list[dict[str, Any]]:
    return json.loads((FIXTURES / "invalid.json").read_text())["cases"]


# ---------------------------------------------------------------------------------------------------------------
# generator
# ---------------------------------------------------------------------------------------------------------------


def test_generated_files_are_up_to_date(generate: ModuleType):
    stale = generate.check(generate.outputs())
    assert not stale, f"run `python extensions/rcs_webxr/protocol/generate.py` to update: {stale}"


def test_generation_is_deterministic(generate: ModuleType):
    assert generate.outputs() == generate.outputs()


def test_check_and_write(generate: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    fixtures = tmp_path / "protocol" / "fixtures"
    monkeypatch.setattr(generate, "EXTENSION_DIR", tmp_path)
    monkeypatch.setattr(generate, "FIXTURES_DIR", fixtures)
    target = fixtures / "example.json"
    files = {target: b"{}\n"}
    assert generate.check(files) == ["protocol/fixtures/example.json"]
    generate.write(files)
    assert generate.check(files) == []
    target.write_bytes(b"[]\n")
    assert generate.check(files) == ["protocol/fixtures/example.json"]
    leftover = fixtures / "messages" / "old.json"
    leftover.parent.mkdir()
    leftover.write_text("{}")
    assert generate.check(files) == [
        "protocol/fixtures/example.json",
        "protocol/fixtures/messages/old.json (not generated)",
    ]
    generate.write(files)
    assert not leftover.exists()
    assert generate.check(files) == []


def test_readme_needs_markers(generate: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    readme = tmp_path / "README.md"
    monkeypatch.setattr(generate, "README", readme)
    assert generate.readme_content() is None
    readme.write_text("no markers")
    with pytest.raises(ValueError, match="markers"):
        generate.readme_content()
    readme.write_text(f"before\n{generate.README_BEGIN}\nstale-table-text\n{generate.README_END}\nafter\n")
    content = generate.readme_content().decode()
    assert content.startswith("before\n")
    assert content.endswith("after\n")
    assert "#### `input`" in content
    assert "stale-table-text" not in content


def test_main(generate: ModuleType, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]):
    assert generate.main(["--check"]) == 0
    written: list[dict] = []
    monkeypatch.setattr(generate, "write", written.append)
    assert generate.main([]) == 0
    assert len(written) == 1
    monkeypatch.setattr(generate, "check", lambda _: ["protocol/fixtures/x.json"])
    assert generate.main(["--check"]) == 1
    assert "protocol/fixtures/x.json" in capsys.readouterr().err


def test_generated_typescript_covers_every_message(generate: ModuleType):
    ts = generate.generated_ts()
    for cls in protocol.MESSAGE_TYPES.values():
        assert f"export interface {cls.__name__} {{\n  readonly type: {json.dumps(cls.TYPE)};" in ts
    assert f"export const PROTOCOL_VERSION = {protocol.PROTOCOL_VERSION};" in ts
    assert 'readonly kind: "mesh";' in ts
    assert "readonly vertices: Float32Array;" in ts
    assert "readonly faces: Uint32Array;" in ts
    assert "readonly data: Uint8Array;" in ts


# ---------------------------------------------------------------------------------------------------------------
# golden fixtures
# ---------------------------------------------------------------------------------------------------------------


def test_index_lists_every_example():
    names = [entry["name"] for entry in _index()]
    assert names == list(_examples.example_messages())
    assert {entry["type"] for entry in _index()} == set(protocol.MESSAGE_TYPES)


@pytest.mark.parametrize("entry", _index(), ids=lambda e: e["name"])
def test_fixture_decodes_and_reencodes_identically(entry: dict[str, Any]):
    raw = (FIXTURES / entry["file"]).read_bytes()
    data: str | bytes = raw if entry["file"].endswith(".bin") else raw.decode("utf-8")
    msg = decode(data)
    assert entry["type"] == msg.TYPE
    assert encode(msg) == data
    assert msg == _examples.example_messages()[entry["name"]]


def _array(desc: dict[str, Any]) -> np.ndarray:
    return np.array(desc["data"], dtype=desc["dtype"]).reshape(desc["shape"])


@pytest.mark.parametrize("entry", [e for e in _index() if "expected" in e], ids=lambda e: e["name"])
def test_binary_fixture_matches_expected_content(entry: dict[str, Any]):
    msg = decode((FIXTURES / entry["file"]).read_bytes())
    expected = json.loads((FIXTURES / entry["expected"]).read_text())
    assert expected["type"] == msg.TYPE
    if isinstance(msg, protocol.State):
        frame = expected["frame"]
        assert (msg.frame.scene_id, msg.frame.seq, msg.frame.sim_time) == (
            frame["scene_id"],
            frame["seq"],
            frame["sim_time"],
        )
        np.testing.assert_array_equal(msg.frame.poses, _array(frame["poses"]))
        return
    assert isinstance(msg, protocol.Asset)
    asset = expected["asset"]
    assert msg.asset.id == asset["id"]
    if isinstance(msg.asset, MeshAsset):
        assert asset["kind"] == "mesh"
        for name in ("vertices", "faces", "normals", "uvs"):
            value = getattr(msg.asset, name)
            if asset[name] is None:
                assert value is None
            else:
                np.testing.assert_array_equal(value, _array(asset[name]))
                assert value.dtype == np.dtype(asset[name]["dtype"])
    else:
        assert isinstance(msg.asset, TextureAsset)
        assert asset["kind"] == "texture"
        assert (msg.asset.format, msg.asset.width, msg.asset.height) == (
            asset["format"],
            asset["width"],
            asset["height"],
        )
        assert msg.asset.data == base64.b64decode(asset["data"]["base64"])


@pytest.mark.parametrize("case", _invalid(), ids=lambda c: c["name"])
def test_invalid_fixture_is_rejected(case: dict[str, Any]):
    data: str | bytes = case["text"] if "text" in case else base64.b64decode(case["binary_base64"])
    with pytest.raises(ProtocolError) as info:
        decode(data, direction=case["direction"])
    assert info.value.code == case["code"], str(info.value)


def test_text_fixtures_are_canonical_utf8_without_newline():
    for entry in _index():
        if entry["file"].endswith(".json"):
            raw = (FIXTURES / entry["file"]).read_bytes()
            assert not raw.endswith(b"\n")
            assert json.loads(raw)["type"] == entry["type"]
