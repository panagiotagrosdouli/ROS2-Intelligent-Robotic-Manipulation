"""Import smoke test for the perception package scaffold."""

import sys
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def test_package_imports_from_source():
    import intelligent_arm_perception

    assert intelligent_arm_perception.__file__ is not None
