from importlib.metadata import version

import rcs_webxr


def test_version():
    assert rcs_webxr.__version__ == "0.7.4"
    assert version("rcs_webxr") == rcs_webxr.__version__


def test_subpackages_import():
    import rcs_webxr.core
    import rcs_webxr.sim
    import rcs_webxr.xr_device  # noqa: F401
