# Copyright 2026 The RPent Authors.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Exercise the real diagnostic protocol with a simulated C++ transport only."""

import importlib
import json
import shutil
import subprocess
import time
from pathlib import Path

import pytest


@pytest.fixture
def module(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[3] / "calibration_tools")
    )
    return importlib.import_module("activate_gripper")


@pytest.fixture(scope="module")
def tool(tmp_path_factory):
    compiler = shutil.which("g++")
    if not compiler:
        pytest.skip("C++ compiler required for helper protocol integration")
    root = Path(__file__).resolve().parents[3]
    work = tmp_path_factory.mktemp("activation-helper")
    fake = work / "fake.cpp"
    fake.write_text(r"""
#include "robotiq_gripper.h"
#include <fstream>
#include <chrono>
#include <thread>
namespace robotiq {
struct Robotiq2FGripper::Impl {GripperStatus s; int reads=0; int init_reads=0;};
Robotiq2FGripper::Robotiq2FGripper(const std::string& device):impl_(new Impl),device_(device){}
Robotiq2FGripper::~Robotiq2FGripper(){close();delete impl_;}
bool Robotiq2FGripper::connect(){connected_=true;impl_->s.activated=true;impl_->s.status=device_.find("ready")!=std::string::npos?3:0; if(device_.find("fault")!=std::string::npos)impl_->s.fault=0x0E;return true;}
void Robotiq2FGripper::close(){connected_=false;}
bool Robotiq2FGripper::set_activation_request(bool enabled){
 std::ofstream(device_+".writes",std::ios::app)<< (enabled?"activate\n":"deactivate\n");
 impl_->s.activated=enabled;impl_->s.status=enabled?1:0;return true;
}
GripperStatus Robotiq2FGripper::get_status(){
 ++impl_->reads;
 if(device_.find("reconnect")!=std::string::npos && impl_->reads<3)impl_->s.fault=9;
 else if(impl_->s.fault==9)impl_->s.fault=0;
 if(impl_->s.status==1 && device_.find("timeout")==std::string::npos && ++impl_->init_reads>=3)impl_->s.status=3;
 return impl_->s;
}
bool Robotiq2FGripper::move(uint8_t p,uint8_t,uint8_t){std::ofstream(device_+".writes",std::ios::app)<<"move\n";impl_->s.goto_requested=true;impl_->s.position=p;impl_->s.requested_position=p;impl_->s.object_detection=3;return true;}
bool Robotiq2FGripper::stop(){std::ofstream(device_+".writes",std::ios::app)<<"stop\n";impl_->s.goto_requested=false;return true;}
}
""")
    exe = work / "fake_gripper_tool"
    source = root / "pi05_control/vendor/robolab_bridge_src"
    subprocess.run(
        [
            compiler,
            "-std=c++17",
            "-pthread",
            "-I" + str(source),
            "-I" + str(root / "pi05_control/vendor/json-3.11.3/include"),
            str(source / "gripper_tool.cpp"),
            str(fake),
            "-o",
            str(exe),
        ],
        check=True,
        capture_output=True,
        timeout=45,
    )
    return exe


def profile(tmp_path, scenario):
    device = tmp_path / scenario
    path = tmp_path / "profile.json"
    path.write_text(
        json.dumps(
            {
                "gripper_type": "robotiq_2f85",
                "gripper_device": str(device),
                "robotiq_closed_position": 227,
                "gripper_speed": 64,
                "gripper_force": 64,
            }
        )
    )
    return path, Path(str(device) + ".writes")


@pytest.mark.parametrize("scenario", ["inactive", "reconnect"])
def test_activation_completes_without_close_command(module, tool, tmp_path, scenario):
    p, writes = profile(tmp_path, scenario)
    result = module.initialize_gripper(tool, p, tmp_path / "log")
    assert result["state"] == "activated"
    assert result["feedback"]["status"] == 3 and result["feedback"]["fault"] == 0
    assert writes.read_text().splitlines() == ["deactivate", "activate"]


def test_ready_device_untouched(module, tool, tmp_path):
    p, writes = profile(tmp_path, "ready")
    result = module.initialize_gripper(tool, p, tmp_path / "log")
    assert result["state"] == "already_ready" and not writes.exists()


def test_fault_is_not_reset(module, tool, tmp_path):
    p, writes = profile(tmp_path, "fault")
    with pytest.raises(ValueError, match="gFLT=14"):
        module.initialize_gripper(tool, p, tmp_path / "log")
    assert not writes.exists()


def test_activation_timeout_cancels_without_retry(module, tool, tmp_path):
    p, writes = profile(tmp_path, "timeout")
    with pytest.raises(TimeoutError):
        module.initialize_gripper(tool, p, tmp_path / "log", timeout_s=0.8)
    assert writes.read_text().splitlines() == ["deactivate", "activate", "deactivate"]


def test_helper_watchdog_cancels_activation(module, tool, tmp_path):
    connection = module.ToolConnection(
        tool, str(tmp_path / "timeout"), tmp_path / "log"
    )
    try:
        connection.request({"op": "status"})
        connection.request({"op": "activate"})
        time.sleep(0.4)
        assert connection.process.wait(timeout=2) == 1
    finally:
        connection.close()
    assert (tmp_path / "timeout.writes").read_text().splitlines() == [
        "deactivate",
        "deactivate",
    ]


def test_helper_eof_cancels_activation(module, tool, tmp_path):
    c = module.ToolConnection(tool, str(tmp_path / "inactive"), tmp_path / "log")
    c.request({"op": "status"})
    c.request({"op": "activate"})
    c.close()
    assert (tmp_path / "inactive.writes").read_text().splitlines() == [
        "deactivate",
        "deactivate",
    ]


def test_activation_protocol_rejects_stale_feedback(module, tool, tmp_path):
    c = module.ToolConnection(tool, str(tmp_path / "inactive"), tmp_path / "log")
    try:
        c.request({"op": "status"})
        time.sleep(0.3)
        with pytest.raises(ValueError, match="fresh fault-free"):
            c.request({"op": "activate"})
    finally:
        c.close()
    assert not (tmp_path / "inactive.writes").exists()


@pytest.mark.parametrize("enabled,demo", [(False, False), (True, True)])
def test_startup_opt_out_never_opens_device(
    module, monkeypatch, tmp_path, enabled, demo
):
    def forbidden(*args):
        pytest.fail("Must not access hardware")

    monkeypatch.setattr(module, "initialize_gripper", forbidden)
    result = module.startup_check(
        enabled, demo, tmp_path / "tool", tmp_path / "profile", tmp_path / "log"
    )
    assert result["state"] == "skipped"


def test_startup_failure_report(module, tool, tmp_path):
    p, writes = profile(tmp_path, "fault")
    result = module.startup_check(True, False, tool, p, tmp_path / "log")
    assert result["state"] == "failed" and "gFLT=14" in result["error"]
    assert not writes.exists()
