import importlib.util
from pathlib import Path
from types import ModuleType

import pytest

GENERATE_PY = Path(__file__).resolve().parents[1] / "protocol" / "generate.py"


@pytest.fixture(scope="module")
def generate() -> ModuleType:
    spec = importlib.util.spec_from_file_location("rcs_webxr_protocol_generate", GENERATE_PY)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_generated_files_are_up_to_date(generate: ModuleType):
    stale = generate.check(generate.outputs())
    assert not stale, f"run `python extensions/rcs_webxr/protocol/generate.py` to update: {stale}"


def test_generation_is_deterministic(generate: ModuleType):
    assert generate.outputs() == generate.outputs()


def test_check_mode_reports_stale_files(generate: ModuleType, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(generate, "EXTENSION_DIR", tmp_path)
    target = tmp_path / "protocol" / "fixtures" / "example.json"
    files = {target: b"{}\n"}
    assert generate.check(files) == ["protocol/fixtures/example.json"]
    generate.write(files)
    assert generate.check(files) == []
    target.write_bytes(b"[]\n")
    assert generate.check(files) == ["protocol/fixtures/example.json"]


def test_main_check_exit_codes(generate: ModuleType):
    assert generate.main(["--check"]) == 0
