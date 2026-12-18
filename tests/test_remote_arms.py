"""The paired path end to end, with the SDK's simulated arms behind the front door."""

import socket
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("metal_arm")

from makermods_station.client import StationClient
from makermods_station.remote import operatorcli, service
from makermods_station.remote.state import ArmEntry, OperatorStore, StateError
from makermods_station.teleop import cockpit
from makermods_station.teleop import host as host_mod
from makermods_station.teleop import quest as quest_mod
from makermods_station.teleop.quest import QuestLink
from test_remote import Robot, run
from test_teleop_host import TOKEN, Driver, Site, short_quiet_time  # noqa: F401

DRIVE = dict(arm=None, no_cameras=True, wifi=None, quest_port=8730, seconds=None)


@pytest.fixture
def paired_bench(tmp_path):
    sites = [Site(), Site()]
    robot = Robot(tmp_path, [ArmEntry("left", "right", sites[0].http.server_port),
                             ArmEntry("right", "left", sites[1].http.server_port)])
    store = OperatorStore(tmp_path / "operator-computer")
    store.add(robot.paired(robot.pair()))
    time.sleep(0.3)      # the hosts' quiet time since the arms were last moved by hand
    yield SimpleNamespace(sites=sites, robot=robot, store=store, paired=store.find())
    robot.close()
    for site in sites:
        site.close()


@pytest.fixture
def headset(monkeypatch):
    """The page's link, without a headset on USB being asked to open anything."""
    link = QuestLink("127.0.0.1", 0, direct=False)
    asked = []
    monkeypatch.setattr(quest_mod, "link_for", lambda a: asked.append(a) or link)
    yield asked
    link.close()


def test_an_operator_drives_an_arm_through_the_door(paired_bench):
    site = paired_bench.sites[0]
    site.client = StationClient(f"{paired_bench.paired.url}/arms/left", paired_bench.paired.token, timeout=60.0)
    driver = Driver(site)
    driver.start()
    driver.enable()
    driver.pressed = True
    assert driver.phase("following")
    driver.op.close()
    assert site.client._post("/v1/stop", {"confirm_clear": True})["torque"] == "off"
    assert paired_bench.sites[1].host.session is None


def test_revoking_the_operator_makes_its_arm_hold(paired_bench, capsys):
    from makermods_station.remote import hostcli

    site = paired_bench.sites[0]
    site.client = StationClient(f"{paired_bench.paired.url}/arms/left", paired_bench.paired.token, timeout=60.0)
    driver = Driver(site)
    driver.start()
    driver.enable()
    driver.pressed = True
    assert driver.phase("following")
    assert hostcli.command(SimpleNamespace(action="revoke", name="laptop"), paired_bench.robot.store) == 0
    assert "left: its session is ended and the arm holds, torque on" in capsys.readouterr().out
    assert site.host.session is None and site.host.torque_on
    driver.op.close()


def test_check_reports_each_arm(paired_bench, tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(operatorcli, "headset_state", lambda: ("ok", "connected over USB"))
    assert run(operatorcli.check, tmp_path, seconds=0.2) == 0
    out = capsys.readouterr().out
    assert "arm left" in out and "arm right" in out and "torque off" in out and "FAIL" not in out
    paired_bench.sites[1].http.shutdown()
    paired_bench.sites[1].http.server_close()
    assert run(operatorcli.check, tmp_path, seconds=0.2) == 1
    assert "FAIL  arm right" in capsys.readouterr().out


def test_drive_gives_each_arm_its_controller_and_offers_to_park(paired_bench, headset, tmp_path, capsys, monkeypatch):
    seen = {}

    def control(specs, seconds):
        seen["arms"] = [(s.name, s.client.url.removeprefix(paired_bench.paired.url), s.source.hands) for s in specs]
        seen["hand"] = specs[0].source([]).hand
        for site in paired_bench.sites:
            site.arm.enable(speed=5.0)
        return 0

    monkeypatch.setattr(cockpit, "control", control)
    monkeypatch.setattr("builtins.input", lambda prompt: "clear" if "Type 'clear'" in prompt else "park")
    assert run(operatorcli.drive, tmp_path, **DRIVE) == 0
    out = capsys.readouterr().out
    assert seen["arms"] == [("left", "/arms/left", True), ("right", "/arms/right", True)]
    assert "right controller -> arm left" in out and "left controller -> arm right" in out
    assert [site.host.torque_on for site in paired_bench.sites] == [False, False]
    assert seen["hand"] == "right" and headset[0].open_in_headset and headset[0].cameras is None


def test_declining_the_park_leaves_torque_on_and_says_how_to_park(paired_bench, headset, tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(cockpit, "control", lambda specs, seconds: paired_bench.sites[0].arm.enable(speed=5.0) or 0)
    monkeypatch.setattr("builtins.input", lambda prompt: "clear" if "Is the area clear, with" in prompt else "")
    monkeypatch.setattr(cockpit, "confirm_clear", lambda: True)
    assert run(operatorcli.drive, tmp_path, **{**DRIVE, "arm": ["left"]}) == 1
    assert "mm park" in capsys.readouterr().err and paired_bench.sites[0].host.torque_on
    monkeypatch.setattr("builtins.input", lambda prompt: "clear")
    assert run(operatorcli.park, tmp_path) == 0
    assert not paired_bench.sites[0].host.torque_on
    with pytest.raises(StateError, match="no arm named spare"):
        run(operatorcli.drive, tmp_path, **{**DRIVE, "arm": ["spare"]})


def test_drive_without_the_all_clear_starts_nothing(paired_bench, headset, tmp_path, monkeypatch):
    started = []
    monkeypatch.setattr(cockpit, "control", lambda specs, seconds: started.append(specs) or 0)
    for answer in ("no", EOFError):
        def answered(prompt, answer=answer):
            if answer is EOFError:
                raise EOFError
            return answer
        monkeypatch.setattr("builtins.input", answered)
        assert run(operatorcli.drive, tmp_path, **DRIVE) == 1
    assert started == [] and not any(site.host.torque_on for site in paired_bench.sites)


def test_a_view_only_robot_is_not_driven(tmp_path):
    robot = Robot(tmp_path)
    robot.config.allow_motion = False
    try:
        store = OperatorStore(tmp_path / "operator-computer")
        store.add(robot.paired(robot.pair()))
        with pytest.raises(StateError, match="view only"):
            run(operatorcli.drive, tmp_path, **DRIVE)
    finally:
        robot.close()


class Recorded:
    """An arm's client that notes each time its status is asked."""

    url = "http://192.0.2.1:8765"

    def __init__(self):
        self.asked = 0

    def status(self):
        self.asked += 1
        return {"torque": "on"}


def test_the_plain_drive_command_asks_the_arms_nothing_when_the_all_clear_is_not_given(monkeypatch, capsys):
    client = Recorded()
    spec = cockpit.ArmSpec("left", client, SimpleNamespace(hands=True))
    monkeypatch.setattr(cockpit, "arm_specs", lambda texts, token, a: [spec])
    monkeypatch.setattr(cockpit, "control", lambda specs, seconds: 0)
    arguments = SimpleNamespace(arm=["left=192.0.2.1,quest3s:left"], seconds=None)
    monkeypatch.setattr("builtins.input", lambda prompt: "no")
    assert cockpit.drive(TOKEN, arguments) == 1 and client.asked == 0
    monkeypatch.setattr("builtins.input", lambda prompt: "clear")
    assert cockpit.drive(TOKEN, arguments) == 0 and client.asked == 1
    assert "left: torque is ON" in capsys.readouterr().err


def test_a_host_that_could_not_start_asks_to_be_started_again(tmp_path, monkeypatch):
    token = tmp_path / "token"
    token.write_text(TOKEN)

    class Unpowered:
        def connect(self):
            raise RuntimeError("no motor answered")

    monkeypatch.setattr(host_mod, "_arm", lambda a: Unpowered())
    assert host_mod.main(["--sim", "--token-file", str(token)]) == service.NOT_READY
    monkeypatch.undo()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as taken:
        taken.bind(("127.0.0.1", 0))
        port = str(taken.getsockname()[1])
        assert host_mod.main(["--sim", "--token-file", str(token), "--port", port]) == service.NOT_READY
