from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def params_dir() -> Path:
    """The repository's real params/ directory."""
    return REPO_ROOT / "params"
