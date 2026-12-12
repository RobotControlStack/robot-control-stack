"""Builds the browser app bundle into the package before setuptools collects the package data.

All metadata lives in pyproject.toml; this file only adds the build hook. The bundle is built with
`npm ci && npm run build` in `web/` and written to `src/rcs_webxr/web_dist`, which needs Node 20.
Set RCS_WEBXR_SKIP_WEB_BUILD=1 to reuse an existing bundle, e.g. in CI steps that built it already.
"""

import os
import shutil
import subprocess
from collections.abc import Callable
from pathlib import Path
from typing import Any, ClassVar

from setuptools import Command, setup
from setuptools.command.build import build
from setuptools.errors import ExecError, PlatformError

HERE = Path(__file__).resolve().parent
WEB_DIR = HERE / "web"
WEB_DIST = HERE / "src" / "rcs_webxr" / "web_dist"
SKIP_ENV = "RCS_WEBXR_SKIP_WEB_BUILD"
MIN_NODE_MAJOR = 20
NODE_REQUIRED_MSG = (
    f"rcs_webxr: building the browser app needs Node.js {MIN_NODE_MAJOR} or newer with npm. "
    "Install Node 20 (https://nodejs.org) or install a released wheel with `pip install rcs-webxr`."
)


def _bundle_exists() -> bool:
    return (WEB_DIST / "index.html").is_file()


def _node_major(node: str) -> int:
    out = subprocess.run([node, "--version"], capture_output=True, text=True, check=True).stdout.strip()
    return int(out.lstrip("v").split(".")[0])


def build_web_bundle() -> None:
    """Runs `npm ci && npm run build` in web/, unless skipped or the sources are not there."""
    if os.environ.get(SKIP_ENV) == "1":
        if _bundle_exists():
            print(f"rcs_webxr: {SKIP_ENV}=1, using the existing bundle in {WEB_DIST}")
            return
        msg = f"rcs_webxr: {SKIP_ENV}=1 but {WEB_DIST / 'index.html'} does not exist; build it with `npm run build`"
        raise ExecError(msg)
    if not (WEB_DIR / "package.json").is_file():
        # e.g. an sdist without the web sources: the bundle must have been shipped instead
        if _bundle_exists():
            return
        msg = f"rcs_webxr: neither the web sources in {WEB_DIR} nor a built bundle in {WEB_DIST} were found"
        raise ExecError(msg)

    node = shutil.which("node")
    npm = shutil.which("npm")
    if node is None or npm is None:
        raise PlatformError(NODE_REQUIRED_MSG)
    major = _node_major(node)
    if major < MIN_NODE_MAJOR:
        msg = f"{NODE_REQUIRED_MSG} Found Node {major}."
        raise PlatformError(msg)

    for cmd in ([npm, "ci"], [npm, "run", "build"]):
        print(f"rcs_webxr: running `{' '.join(cmd[1:])}` in {WEB_DIR}")
        result = subprocess.run(cmd, cwd=WEB_DIR, check=False)
        if result.returncode != 0:
            msg = f"rcs_webxr: `npm {' '.join(cmd[1:])}` failed in {WEB_DIR} with exit code {result.returncode}"
            raise ExecError(msg)
    if not _bundle_exists():
        msg = f"rcs_webxr: `npm run build` did not produce {WEB_DIST / 'index.html'}"
        raise ExecError(msg)


class BuildWeb(Command):
    """Builds the browser bundle. Runs as the first `build` sub-command, also for editable installs."""

    description = "build the rcs_webxr browser app bundle with npm"
    user_options: ClassVar[list[tuple[str, str | None, str]]] = []

    def initialize_options(self) -> None:
        pass

    def finalize_options(self) -> None:
        pass

    def run(self) -> None:
        build_web_bundle()


class BuildWithWeb(build):
    sub_commands: ClassVar[list[tuple[str, Callable[[Any], bool] | None]]] = [("build_web", None), *build.sub_commands]


if __name__ == "__main__":
    # types-setuptools declares `cmdclass` as a dict-like protocol whose `get` mypy 1.10 does not match against
    # any `dict`, whatever its value type; both values are distutils commands, which is what setup() expects.
    setup(cmdclass={"build": BuildWithWeb, "build_web": BuildWeb})  # type: ignore[arg-type]
