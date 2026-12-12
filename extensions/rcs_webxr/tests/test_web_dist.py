import importlib.util
import subprocess
from pathlib import Path
from types import ModuleType

import pytest
import rcs_webxr

SETUP_PY = Path(__file__).resolve().parents[1] / "setup.py"


def test_web_dist_contains_index():
    dist = rcs_webxr.web_dist_path()
    assert dist.is_dir()
    index = dist / "index.html"
    assert index.is_file()
    assert "<title>RCS WebXR</title>" in index.read_text()


def test_web_dist_contains_the_third_party_notices():
    """The build writes the licenses of the bundled npm packages next to index.html; the wheel ships them."""
    notices = rcs_webxr.web_dist_path() / "THIRD_PARTY_NOTICES.txt"
    assert notices.is_file()
    text = notices.read_text()
    assert "three " in text and "License: MIT" in text
    assert "Copyright © 2010-" in text and "three.js authors" in text
    assert "Permission is hereby granted" in text


@pytest.fixture()
def setup_py(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    # setup.py only calls setup() when run as __main__, so it can be imported here
    monkeypatch.delenv("RCS_WEBXR_SKIP_WEB_BUILD", raising=False)
    spec = importlib.util.spec_from_file_location("rcs_webxr_setup", SETUP_PY)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_build_fails_clearly_without_node(setup_py: ModuleType, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(setup_py.shutil, "which", lambda _: None)
    with pytest.raises(setup_py.PlatformError, match="Node.js 20"):
        setup_py.build_web_bundle()


def test_build_fails_clearly_with_old_node(setup_py: ModuleType, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setattr(setup_py.shutil, "which", lambda name: f"/usr/bin/{name}")
    monkeypatch.setattr(setup_py, "_node_major", lambda _: 18)
    with pytest.raises(setup_py.PlatformError, match="Found Node 18"):
        setup_py.build_web_bundle()


def test_skip_env_uses_existing_bundle(setup_py: ModuleType, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("RCS_WEBXR_SKIP_WEB_BUILD", "1")

    def no_subprocess(*_args, **_kwargs):
        pytest.fail("the build must not run npm when skipped")

    monkeypatch.setattr(setup_py.subprocess, "run", no_subprocess)
    setup_py.build_web_bundle()


def test_skip_env_without_bundle_fails(setup_py: ModuleType, monkeypatch: pytest.MonkeyPatch):
    monkeypatch.setenv("RCS_WEBXR_SKIP_WEB_BUILD", "1")
    monkeypatch.setattr(setup_py, "WEB_DIST", Path(__file__).parent / "missing_web_dist")
    with pytest.raises(setup_py.ExecError, match="does not exist"):
        setup_py.build_web_bundle()


def test_node_major_parses_version(setup_py: ModuleType, monkeypatch: pytest.MonkeyPatch):
    def fake_run(cmd, **_kwargs):
        return subprocess.CompletedProcess(cmd, 0, stdout="v20.19.2\n")

    monkeypatch.setattr(setup_py.subprocess, "run", fake_run)
    assert setup_py._node_major("node") == 20
