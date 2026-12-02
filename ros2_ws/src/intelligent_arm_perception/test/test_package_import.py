"""Import smoke test for the perception package scaffold."""


def test_package_imports_from_source():
    import intelligent_arm_perception

    assert intelligent_arm_perception.__file__ is not None
