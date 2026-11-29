"""The type hashes of the C++ library against Python's (spec section 8, rule 8.5): C++ holds them as constants
(``ros::type_hashes()`` in cpp/src/ros.cpp), Python computes ours from the definitions (msgdefs.py; tests/test_ros.py
checks that ``ros.TYPE_HASHES`` holds those values). Every type of either table is in the other with the same hash,
among them the three services of controller_manager_msgs, ``moveit_msgs/msg/RobotState`` and the xblick_msgs types.

Needs the C++ build: XBLICK_CPP_BUILD (as tests/test_cpp_interop.py; skipped without)."""

import subprocess

import pytest

from xblick import ros

from test_cpp_interop import BUILD, tool

pytestmark = pytest.mark.skipif(not BUILD, reason="XBLICK_CPP_BUILD (the C++ build directory) is not set")


def cpp_hashes() -> dict[str, str]:
    done = subprocess.run([tool("xblick-cpp-probe"), "--ros-wire"], input="hashes\n", capture_output=True, text=True,
                          timeout=30, check=True)
    line = done.stdout.strip()
    assert "\n" not in line, done.stdout
    return dict(entry.split("=", 1) for entry in line.split(";"))


def test_cpp_hashes_are_pythons():
    cpp = cpp_hashes()
    assert sorted(set(cpp) ^ set(ros.TYPE_HASHES)) == []
    assert {t: h for t, h in cpp.items() if ros.TYPE_HASHES[t] != h} == {}


def test_cpp_has_the_controller_manager_hashes():
    cpp = cpp_hashes()
    for name in ("ListControllers", "SwitchController", "UnloadController"):
        t = f"controller_manager_msgs/srv/{name}"
        assert cpp[t] == ros.TYPE_HASHES[t], t
