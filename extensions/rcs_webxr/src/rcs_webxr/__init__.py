from importlib.resources import files
from pathlib import Path

__version__ = "0.7.4"


def web_dist_path() -> Path:
    """Directory of the built browser app bundle that ships with the package."""
    return Path(str(files(__name__).joinpath("web_dist")))
