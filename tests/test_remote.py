import configparser
import http.client
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace

import pytest

from makermods_station.client import StationClient, StationError
from makermods_station.remote import hostcli, operatorcli, service
from makermods_station.remote.door import ARM_BODY, WELL_KNOWN, Door, make_server
from makermods_station.remote.state import (CODE_ALPHABET, CODE_ATTEMPTS, CODE_TTL_S, ArmEntry, Busy, OperatorStore,
                                            PairedRobot, RobotConfig, RobotStore, StateError, locked, spoken_code)

LOCAL_TOKEN = "t" * 32


class Upstream:
    """Stands in for an arm's host or the camera sender: answers with what it was asked and its ``status``."""

    def __init__(self):
        self.seen = []
        self.status = {"state": "connected", "torque": "off", "loop_hz": 100.0, "allow_motion": True}
        self.stop_answer = {}           # what a park adds to its answer, such as motors that did not confirm
        self.elsewhere = None           # where /v1/elsewhere redirects to
        self.keeps_sessions = False     # refuses to close a session
        self.on_open = lambda: None     # runs while a session is being opened
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _answer(self):
                body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
                outer.seen.append((self.command, self.path, self.headers.get("Authorization"), body))
                code, answer = 200, {"path": self.path, **outer.status}
                if self.path.endswith("/refused"):
                    code, answer = 409, {"detail": "not now"}
                elif self.path == "/v1/elsewhere":
                    code = 307
                elif (self.command, self.path) == ("POST", "/v1/teleop/sessions"):
                    outer.on_open()
                    answer = {"session": f"session{len(outer.seen)}", "udp_port": 1}
                elif self.command == "DELETE" and outer.keeps_sessions:
                    code, answer = 409, {"detail": "busy"}
                elif (self.command, self.path) == ("POST", "/v1/stop"):
                    outer.status = {**outer.status, "torque": "off"}
                    answer = {"torque": "off", **outer.stop_answer}
                data = json.dumps(answer).encode()
                self.send_response(code)
                if code == 307:
                    self.send_header("Location", outer.elsewhere)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            do_GET = do_POST = do_DELETE = _answer

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_port
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def asked(self, method=None):
        return [path for verb, path, _, _ in self.seen if method in (None, verb)]

    def close(self):
        self.server.shutdown()
        self.server.server_close()


def free_port(*taken) -> int:
    while True:
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
        if port not in taken:
            return port


class Robot:
    def __init__(self, tmp_path, arms=None, cameras=None, camera_port=None):
        self.store = RobotStore(tmp_path / "robot-computer")
        self.store.token_path.parent.mkdir(parents=True)
        self.store.token_path.write_text(LOCAL_TOKEN)
        arms = arms or [ArmEntry("left", "right", free_port())]
        camera_port = camera_port or free_port(*[a.port for a in arms])
        taken = [camera_port, camera_port + 1, *[a.port for a in arms]]     # the port after the cameras' is their UDP
        self.config = RobotConfig("bench", "127.0.0.1", free_port(*taken), arms, cameras or {}, camera_port)
        self.store.save(self.config)
        self.server = make_server(Door(self.config, self.store))
        self.connections = []
        accept = self.server.get_request
        self.server.get_request = lambda: self.connections.append(1) or accept()
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.config.port}"
        self.paired = lambda token: PairedRobot(self.store.robot_id(), "bench", "127.0.0.1", self.config.port, token)

    def pair(self, name="laptop") -> str:
        return StationClient(self.url, "")._post("/v1/pair", {"code": self.store.open_pairing(), "name": name})["token"]

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def upstream():
    u = Upstream()
    yield u
    u.close()


@pytest.fixture
def sender():
    u = Upstream()
    yield u
    u.close()


@pytest.fixture
def robot(tmp_path, upstream, sender):
    r = Robot(tmp_path, [ArmEntry("left", "right", upstream.port)], {"top": "1-2"}, sender.port)
    yield r
    r.close()


@pytest.fixture
def two_arms(tmp_path):
    arms = {"left": Upstream(), "right": Upstream()}
    r = Robot(tmp_path, [ArmEntry(name, name, u.port) for name, u in arms.items()])
    store = OperatorStore(tmp_path / "operator-computer")
    store.add(r.paired(r.pair()))
    yield SimpleNamespace(robot=r, **arms)
    r.close()
    for u in arms.values():
        u.close()


# ── pairing codes and clients ──
def test_a_code_is_easy_to_read_aloud_and_pairs_once(tmp_path):
    store = RobotStore(tmp_path)
    code = store.open_pairing()
    assert len(code) == 12 and set(code) <= set(CODE_ALPHABET)
    token = store.redeem(spoken_code(code).lower(), "laptop", "100.64.0.2")
    assert token and store.client_of(token)["name"] == "laptop"
    assert store.redeem(code, "another", "100.64.0.3") is None


def test_a_code_expires(tmp_path):
    store = RobotStore(tmp_path)
    code = store.open_pairing(now=1000.0)
    assert store.redeem(code, "laptop", "", now=1000.0 + CODE_TTL_S + 1) is None
    assert store.redeem(code, "laptop", "", now=1001.0) is None


def test_a_few_wrong_guesses_close_the_code(tmp_path):
    store = RobotStore(tmp_path)
    code = store.open_pairing()
    for _ in range(CODE_ATTEMPTS):
        assert store.redeem("2" * 12, "guesser", "") is None
    assert store.redeem(code, "laptop", "") is None


def test_a_new_code_replaces_an_unused_one(tmp_path):
    store = RobotStore(tmp_path)
    first, second = store.open_pairing(), store.open_pairing()
    assert store.redeem(first, "laptop", "") is None
    assert store.redeem(second, "laptop", "")


def test_the_robot_keeps_no_token_it_could_drive_with(tmp_path):
    store = RobotStore(tmp_path)
    token = store.redeem(store.open_pairing(), "laptop", "")
    kept = (store.root / "clients.json").read_text()
    assert token not in kept and (store.root / "clients.json").stat().st_mode & 0o077 == 0


def test_a_revoked_client_is_unknown(tmp_path):
    store = RobotStore(tmp_path)
    first = store.redeem(store.open_pairing(), "laptop", "")
    second = store.redeem(store.open_pairing(), "desktop", "")
    assert [c["name"] for c in store.revoke("laptop")] == ["laptop"]
    assert store.client_of(first) is None and store.client_of(second)["name"] == "desktop"
    assert store.revoke(store.clients()[0]["id"]) and store.clients() == []


def test_the_robot_keeps_its_id(tmp_path):
    assert RobotStore(tmp_path).robot_id() == RobotStore(tmp_path).robot_id()
    assert RobotStore(tmp_path / "other").robot_id() != RobotStore(tmp_path).robot_id()


def test_a_configuration_survives_saving_and_names_its_mistakes(tmp_path):
    store = RobotStore(tmp_path)
    config = RobotConfig("bench", "100.64.0.1", arms=[ArmEntry("left", "right", 8701), ArmEntry("right", "left", 8702)],
                         cameras={"top": "1-3.2"})
    store.save(config)
    assert store.load() == config
    one = [ArmEntry("a", "left", 8701)]
    for mistake, said in ((dict(arms=[ArmEntry("a", "left", 8701), ArmEntry("b", "left", 8702)]), "same controller"),
                          (dict(arms=[ArmEntry("a", "left", 8700)]), "same port"),
                          (dict(arms=[ArmEntry("a", "left", 70000)]), "between 1024 and 65535"),
                          (dict(arms=[ArmEntry("my arm", "left", 8701)]), "usable name"),
                          (dict(arms=one, cameras={"top/../x": "1-2"}), "usable name"),
                          (dict(arms=one, cameras={"top": "1-2", "side": "1-2"}), "same USB port"),
                          (dict(arms=one, max_velocity=float("nan")), "positive numbers"),
                          (dict(arms=one, max_acceleration=0.0), "positive numbers"),
                          (dict(arms=one, address="0.0.0.0"), "one computer's address")):
        with pytest.raises(StateError, match=said):
            RobotConfig("bench", **{"address": "100.64.0.1", **mistake}).validate()
    with pytest.raises(StateError, match="mm host setup"):
        RobotStore(tmp_path / "new").load()


def test_an_arms_session_is_remembered_until_it_is_ended_however_many_follow_on_other_arms(tmp_path):
    store = RobotStore(tmp_path)
    laptop, desktop = {"id": "c1", "name": "laptop"}, {"id": "c2", "name": "desktop"}
    store.remember_session(laptop, "left", "s1")
    for n in range(100):
        store.remember_session(desktop, "right", f"r{n}")
    assert store.sessions({"c1"}) == store.sessions({"laptop"}) == {
        "left": {"client": "c1", "name": "laptop", "session": "s1"}}
    assert store.sessions({"c2"})["right"]["session"] == "r99"
    store.forget_session("left", "an-older-one")
    assert store.sessions({"c1"})
    store.forget_session("left", "s1")
    assert store.sessions({"c1"}) == {}


def test_a_lock_that_is_held_can_be_asked_for_without_waiting(tmp_path):
    with locked(tmp_path / "foreground", wait=False):
        with pytest.raises(Busy):
            with locked(tmp_path / "foreground", wait=False):
                pass
    with locked(tmp_path / "foreground", wait=False):
        pass


# ── the front door ──
def test_anyone_may_ask_who_the_robot_is_and_nothing_else(robot):
    identity = StationClient(robot.url, "")._get(WELL_KNOWN)
    assert identity["id"] == robot.store.robot_id() and identity["name"] == "bench"
    for token in ("", "wrong", LOCAL_TOKEN):
        with pytest.raises(StationError) as e:
            StationClient(robot.url, token)._get("/v1/robot")
        assert e.value.status == 401
        with pytest.raises(StationError) as e:
            StationClient(robot.url, token)._get("/arms/left/v1/status")
        assert e.value.status == 401


def test_a_wrong_code_does_not_pair(robot):
    robot.store.open_pairing()
    with pytest.raises(StationError) as e:
        StationClient(robot.url, "")._post("/v1/pair", {"code": "2" * 12, "name": "laptop"})
    assert e.value.status == 403 and "mm host pair" in e.value.message
    assert robot.store.clients() == []


def test_a_paired_computer_sees_the_arms_and_which_controller_drives_each(robot):
    described = StationClient(robot.url, robot.pair())._get("/v1/robot")
    assert described["arms"] == [{"name": "left", "hand": "right"}] and described["cameras"] == ["top"]
    assert described["client"] == "laptop" and described["allow_motion"] is True


def test_requests_for_an_arm_go_on_with_the_robots_own_token(robot, upstream):
    client = StationClient(f"{robot.url}/arms/left", robot.pair())
    assert client._post("/v1/teleop/enable", {"session": "s", "confirm_clear": True})["path"] == "/v1/teleop/enable"
    assert client._request("DELETE", "/v1/teleop/sessions/abc")["path"] == "/v1/teleop/sessions/abc"
    method, path, authorization, body = upstream.seen[0]
    assert (method, authorization) == ("POST", f"Bearer {LOCAL_TOKEN}")
    assert json.loads(body) == {"session": "s", "confirm_clear": True}


def test_an_arms_refusal_reaches_the_operator_as_it_is(robot):
    with pytest.raises(StationError) as e:
        StationClient(f"{robot.url}/arms/left", robot.pair())._get("/v1/refused")
    assert (e.value.status, e.value.message) == (409, "not now")


def test_only_the_arms_and_the_cameras_are_behind_the_door(robot, upstream, sender):
    token = robot.pair()
    for path in ("/arms/other/v1/status", "/arms/left/admin", "/cameras/secret", "/v2/robot"):
        with pytest.raises(StationError) as e:
            StationClient(robot.url, token)._get(path)
        assert e.value.status == 404, path
    assert StationClient(f"{robot.url}/cameras", token)._get("/api/state")["path"] == "/api/state"
    assert upstream.seen == [] and sender.asked() == ["/api/state"]
    assert sender.seen[0][2] == f"Bearer {LOCAL_TOKEN}"


def test_the_robots_own_token_goes_to_its_own_programs_only(robot, upstream, sender, monkeypatch):
    for variable in ("http_proxy", "HTTP_PROXY", "all_proxy"):
        monkeypatch.setenv(variable, f"http://127.0.0.1:{sender.port}")
    upstream.elsewhere = f"http://127.0.0.1:{sender.port}/v1/status"
    door = Door(robot.config, robot.store)
    status, _ = door.forward({"id": "c1", "name": "laptop"}, "GET", "/arms/left/v1/elsewhere", b"")
    assert status == 307 and upstream.asked() == ["/v1/elsewhere"] and sender.seen == []


def test_an_arm_whose_program_is_down_says_so(tmp_path):
    robot = Robot(tmp_path, [ArmEntry("left", "right", free_port())])
    try:
        with pytest.raises(StationError) as e:
            StationClient(f"{robot.url}/arms/left", robot.pair()).status()
        assert e.value.status == 502 and "mm host status" in e.value.message
        with pytest.raises(StationError) as e:
            StationClient(f"{robot.url}/cameras", robot.pair())._get("/api/state")
        assert e.value.status == 404
    finally:
        robot.close()


def test_revoking_takes_effect_at_once_and_a_client_can_unpair_itself(robot):
    first, second = robot.pair("laptop"), robot.pair("desktop")
    robot.store.revoke("laptop")
    with pytest.raises(StationError) as e:
        StationClient(robot.url, first)._get("/v1/robot")
    assert e.value.status == 401
    StationClient(robot.url, second)._request("DELETE", "/v1/pair")
    assert robot.store.clients() == []


def test_a_large_body_is_refused(robot):
    with pytest.raises(StationError) as e:
        StationClient(f"{robot.url}/arms/left", robot.pair())._post("/v1/stop", {"padding": "x" * (ARM_BODY + 1)})
    assert e.value.status == 413


def raw(robot, method, path, headers, body=b""):
    connection = http.client.HTTPConnection("127.0.0.1", robot.config.port, timeout=5)
    try:
        connection.putrequest(method, path)
        for name, value in headers.items():
            connection.putheader(name, value)
        connection.endheaders(body)
        response = connection.getresponse()
        return response.status, response.getheader("Connection"), json.loads(response.read())
    finally:
        connection.close()


def test_a_body_the_door_cannot_measure_is_refused_and_its_connection_closed(robot, upstream):
    token = {"Authorization": f"Bearer {robot.pair()}"}
    chunked = raw(robot, "POST", "/arms/left/v1/stop", {**token, "Transfer-Encoding": "chunked"}, b"2\r\n{}\r\n0\r\n\r\n")
    assert chunked[:2] == (411, "close")
    assert raw(robot, "POST", "/arms/left/v1/stop", {**token, "Content-Length": "many"})[:2] == (400, "close")
    assert raw(robot, "GET", "/v1/robot", {"Content-Length": "2"}, b"{}")[:2] == (401, "close")
    assert raw(robot, "POST", "/arms/left/v1/stop", {**token, "Transfer-Encoding": ""})[0] == 411
    for length in ("+2", "0x2", "2_0", "٢"):
        answer = raw(robot, "POST", "/arms/left/v1/stop", {**token, "Content-Length": length.encode()}, b"{}")
        assert answer[:2] == (400, "close"), length
    assert upstream.seen == []


def send(robot, text):
    with socket.create_connection(("127.0.0.1", robot.config.port), timeout=5) as s:
        s.sendall(text.encode())
        s.shutdown(socket.SHUT_WR)
        answer = b""
        while chunk := s.recv(4096):
            answer += chunk
    return answer.decode()


def test_two_lengths_or_a_body_that_ends_early_are_refused(robot, upstream):
    start = f"POST /arms/left/v1/stop HTTP/1.1\r\nHost: x\r\nAuthorization: Bearer {robot.pair()}\r\n"
    assert send(robot, start + "Content-Length: 2\r\nContent-Length: 40\r\n\r\n{}").startswith("HTTP/1.1 400")
    assert send(robot, start + "Content-Length: 40\r\n\r\n{}").startswith("HTTP/1.1 400")
    assert upstream.seen == []
    assert send(robot, start + "Content-Length: 2\r\n\r\n{}").startswith("HTTP/1.1 200")


def test_a_request_that_takes_too_long_to_arrive_loses_its_connection(robot, monkeypatch):
    from makermods_station.remote import door as door_mod
    monkeypatch.setattr(door_mod, "READ_S", 0.4)
    with socket.create_connection(("127.0.0.1", robot.config.port), timeout=5) as slow:
        began = time.monotonic()
        try:
            for byte in f"GET {WELL_KNOWN} HTTP/1.1\r\nHost: x\r\nX-Slow: {'a' * 400}".encode():
                slow.sendall(bytes([byte]))
                time.sleep(0.01)
            assert slow.recv(100) == b""
        except ConnectionError:
            pass
        assert time.monotonic() - began < 3.0
    assert StationClient(robot.url, "")._get(WELL_KNOWN)["name"] == "bench"


def test_a_body_sent_where_none_belongs_is_not_taken_for_the_next_request(robot):
    connection = http.client.HTTPConnection("127.0.0.1", robot.config.port, timeout=5)
    try:
        for _ in range(2):
            connection.request("GET", WELL_KNOWN, body=b"", headers={"Content-Length": "0"})
            response = connection.getresponse()
            assert (response.status, json.loads(response.read())["name"]) == (200, "bench")
        connection.request("GET", WELL_KNOWN, body=b"GET /v1/robot HTTP/1.1\r\n\r\n")
        response = connection.getresponse()
        assert response.status == 413 and response.getheader("Connection") == "close"
    finally:
        connection.close()
    assert len(robot.connections) == 1


def test_more_connections_than_the_door_serves_at_once_are_dropped(robot):
    robot.server.slots = threading.BoundedSemaphore(2)
    idle = [socket.create_connection(("127.0.0.1", robot.config.port)) for _ in range(2)]
    try:
        assert wait_for(lambda: len(robot.connections) == 2)
        with socket.create_connection(("127.0.0.1", robot.config.port), timeout=5) as third:
            third.sendall(f"GET {WELL_KNOWN} HTTP/1.1\r\nHost: x\r\n\r\n".encode())
            try:
                assert third.recv(100) == b""
            except ConnectionError:
                pass
    finally:
        for s in idle:
            s.close()

    def answers():
        try:
            return StationClient(robot.url, "", timeout=2.0)._get(WELL_KNOWN)["name"] == "bench"
        except StationError:
            return False
    assert wait_for(answers)


def wait_for(condition, seconds=5.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def test_revoking_a_computer_ends_the_session_it_opened_and_no_other(two_arms, capsys):
    robot = two_arms.robot
    tokens = {"tablet": robot.pair("tablet"), "desktop": robot.pair("desktop")}
    opened = {arm: StationClient(f"{robot.url}/arms/{arm}", tokens[name])._post("/v1/teleop/sessions", {})["session"]
              for arm, name in (("left", "tablet"), ("right", "desktop"))}
    assert hostcli.command(SimpleNamespace(action="revoke", name="tablet"), robot.store) == 0
    out = capsys.readouterr().out
    assert "revoked tablet" in out and "left: its session is ended" in out and "right" not in out
    assert two_arms.left.asked("DELETE") == [f"/v1/teleop/sessions/{opened['left']}"]
    assert two_arms.left.seen[-1][2] == f"Bearer {LOCAL_TOKEN}" and two_arms.right.asked("DELETE") == []
    answer = StationClient(robot.url, tokens["desktop"])._request("DELETE", "/v1/pair")
    assert answer == {"unpaired": "desktop", "not_ended": []}
    assert two_arms.right.asked("DELETE") == [f"/v1/teleop/sessions/{opened['right']}"]
    assert hostcli.command(SimpleNamespace(action="revoke", name="tablet"), robot.store) == 1


def test_a_session_the_operator_closed_itself_is_not_ended_again(robot, upstream, capsys):
    client = StationClient(f"{robot.url}/arms/left", robot.pair())
    client._request("DELETE", f"/v1/teleop/sessions/{client._post('/v1/teleop/sessions', {})['session']}")
    assert hostcli.command(SimpleNamespace(action="revoke", name="laptop"), robot.store) == 0
    assert "It had no session open." in capsys.readouterr().out and len(upstream.asked("DELETE")) == 1


def test_a_session_that_could_not_be_ended_is_said_and_can_be_ended_later(robot, upstream, capsys):
    opened = StationClient(f"{robot.url}/arms/left", robot.pair())._post("/v1/teleop/sessions", {})["session"]
    upstream.keeps_sessions = True
    assert hostcli.command(SimpleNamespace(action="revoke", name="laptop"), robot.store) == 1
    out, err = capsys.readouterr()
    assert "left: its session could NOT be ended (busy)" in out and "can still move that arm" in err
    assert robot.store.clients() == []
    upstream.keeps_sessions = False
    assert hostcli.command(SimpleNamespace(action="revoke", name="laptop"), robot.store) == 0
    assert "left: its session is ended" in capsys.readouterr().out
    assert upstream.asked("DELETE") == [f"/v1/teleop/sessions/{opened}"] * 2
    assert hostcli.command(SimpleNamespace(action="revoke", name="laptop"), robot.store) == 1


def test_a_computer_revoked_while_its_session_was_opening_does_not_get_the_session(robot, upstream):
    token = robot.pair()
    upstream.on_open = lambda: robot.store.revoke("laptop")
    with pytest.raises(StationError) as e:
        StationClient(f"{robot.url}/arms/left", token)._post("/v1/teleop/sessions", {})
    assert e.value.status == 401
    assert upstream.asked("DELETE") == [f"/v1/teleop/sessions/session{len(upstream.seen) - 1}"]
    assert robot.store.sessions({"laptop"}) == {}


def test_unpairing_says_when_the_session_could_not_be_ended(robot, upstream, tmp_path, capsys):
    token = robot.pair()
    OperatorStore(tmp_path / "operator-computer").add(robot.paired(token))
    StationClient(f"{robot.url}/arms/left", token)._post("/v1/teleop/sessions", {})
    upstream.keeps_sessions = True
    assert run(operatorcli.unpair, tmp_path, name="bench") == 0
    assert "could NOT be ended (left: its session could NOT be ended (busy))" in capsys.readouterr().out
    assert robot.store.clients() == [] and robot.store.sessions({"laptop"})


def test_the_robots_token_is_not_sent_to_an_address_that_left_this_computer(tmp_path, monkeypatch):
    store = RobotStore(tmp_path)
    config = RobotConfig("bench", "192.0.2.7", arms=[ArmEntry("left", "left", 8701)])
    connected = []
    monkeypatch.setattr(http.client.HTTPConnection, "request", lambda *a, **k: connected.append(a))
    assert "no longer an address of this computer" in service.ask(config, store, 8701, "/v1/status")["error"]
    assert service.torque(config, store) == {"left": "unknown"} and connected == []


# ── the robot computer's programs ──
def bench(tmp_path, **changes):
    config = RobotConfig("bench", "100.64.0.1", arms=[ArmEntry("left", "right", 8701), ArmEntry("right", "left", 8702)])
    for key, value in changes.items():
        setattr(config, key, value)
    return config, RobotStore(tmp_path)


def test_an_arms_host_gets_the_configured_limits(tmp_path):
    config, store = bench(tmp_path)
    args = service.arm_args(config, store, "right")
    assert args[:6] == ["--arm", "right", "--bind", "100.64.0.1", "--port", "8702"]
    assert "--allow-motion" in args and "--damping-lead" in args and args[args.index("--max-velocity") + 1] == "3.0"
    config.allow_motion = config.damping_lead = False
    config.sim = True
    args = service.arm_args(config, store, "left")
    assert args[0] == "--sim" and "--allow-motion" not in args and "--damping-lead" not in args


def unit(text):
    parsed = configparser.RawConfigParser()
    parsed.optionxform = str
    parsed.read_string(text)
    return parsed


def test_the_units_never_kill_or_restart_an_arm_that_held_torque(tmp_path):
    config, store = bench(tmp_path)
    files = service.units(config, store)
    assert set(files) == {service.TARGET, service.DOOR_UNIT, service.ARM_TEMPLATE}
    assert unit(files[service.TARGET])["Unit"]["Wants"].split() == [
        service.DOOR_UNIT, "makermods-teleop-arm@left.service", "makermods-teleop-arm@right.service"]
    arm = unit(files[service.ARM_TEMPLATE])["Service"]
    assert arm["ExecStart"].endswith("-m makermods_station.cli host arm %i")
    assert {key: arm[key] for key in arm if key != "ExecStart"} == {
        "KillSignal": "SIGTERM", "KillMode": "process", "SendSIGKILL": "no", "TimeoutStopSec": "infinity",
        "Restart": "no", "RestartForceExitStatus": str(service.NOT_READY), "RestartSec": "5"}
    assert unit(files[service.DOOR_UNIT])["Service"]["Restart"] == "always"


def test_each_arms_torque_is_on_off_down_or_unknown(tmp_path):
    hosts = [Upstream() for _ in range(4)]
    try:
        hosts[0].status["torque"] = "on"
        hosts[2].status["unconfirmed_motors"] = [3]
        hosts[3].status = {"detail": "starting"}
        arms = [ArmEntry(name, "left", u.port) for name, u in zip(("on", "off", "unconfirmed", "odd"), hosts)]
        config = RobotConfig("bench", "127.0.0.1", arms=arms + [ArmEntry("down", "left", free_port())])
        assert service.torque(config, RobotStore(tmp_path)) == {
            "on": "on", "off": "off", "unconfirmed": "unconfirmed", "odd": "unknown", "down": "down"}
    finally:
        for u in hosts:
            u.close()


def systemctl_listing(*units, calls=None, listed=0):
    lines = "".join(f"{name} loaded {state} sub makermods-station teleoperation\n" for name, state in units)

    def systemctl(*args, **kwargs):
        if calls is not None and args[0] != "list-units":
            calls.append(" ".join(args))
        return SimpleNamespace(stdout=lines if args[0] == "list-units" else "", stderr="no bus", returncode=listed)
    return systemctl


def test_a_stop_that_left_a_unit_running_says_so_after_telling_a_host_that_stayed_once_more(monkeypatch):
    calls = []
    monkeypatch.setattr(service, "systemctl", systemctl_listing(
        (service.arm_unit("left"), "deactivating"), (service.DOOR_UNIT, "inactive"), (service.CAMERAS_UNIT, "failed"),
        calls=calls))
    with pytest.raises(StateError, match=r"still running: makermods-teleop-arm@left\.service\. .*mm host park"):
        service.stop()
    assert calls[0] == f"kill --signal=SIGTERM {service.arm_unit('left')}" and calls[1].startswith("stop ")
    monkeypatch.setattr(service, "systemctl", systemctl_listing((service.DOOR_UNIT, "inactive")))
    service.stop()


def test_a_systemd_that_does_not_answer_is_not_taken_for_a_stopped_service(monkeypatch):
    monkeypatch.setattr(service, "systemctl", systemctl_listing(listed=1))
    with pytest.raises(StateError, match="did not list the service's units: no bus"):
        service.stop()


def test_the_camera_unit_names_each_camera_and_an_outside_interpreter_sees_only_this_package(tmp_path):
    config, store = bench(tmp_path, cameras={"top": "1-3.2", "left_wrist": "3-4"}, camera_python="/usr/bin/python3")
    files = service.units(config, store)
    unit = files[service.CAMERAS_UNIT]
    assert "/usr/bin/python3 -m makermods_station.media --bind 100.64.0.1 --port 8710" in unit
    assert "--camera top=1-3.2 --camera left_wrist=3-4" in unit and service.CAMERAS_UNIT in files[service.TARGET]
    folder = store.root / "pythonpath"
    assert f"PYTHONPATH={folder}" in unit and [p.name for p in folder.iterdir()] == ["makermods_station"]
    assert (folder / "makermods_station" / "media" / "__main__.py").exists()


def test_a_command_survives_systemds_own_special_characters():
    assert service.exec_line(["/opt/100%/python", "-m", "x", "a$b"]) == "/opt/100%%/python -m x 'a$$b'"


# ── mm host setup ──
def setup_arguments(**changes):
    a = dict(address=None, name=None, port=8700, arm=None, camera=None, no_cameras=False, max_velocity=3.0,
             max_acceleration=25.0, no_damping_lead=False, view_only=False, sim=True, no_start=True, yes=True)
    return SimpleNamespace(**{**a, **changes})


def test_arms_named_left_and_right_get_those_controllers_and_others_what_is_free():
    assert hostcli.propose_hands(["left", "right"]) == {"left": "left", "right": "right"}
    assert hostcli.propose_hands(["arm1", "arm2"]) == {"arm1": "left", "arm2": "right"}
    assert hostcli.propose_hands(["spare", "right"]) == {"right": "right", "spare": "left"}


def test_a_wrist_camera_is_named_for_the_controller_driving_its_arm():
    crossed = {"left": "right", "right": "left"}
    assert hostcli.camera_name("left_wrist", crossed) == "right_wrist"
    assert hostcli.camera_name("top", crossed) == "top"
    assert hostcli.camera_name("arm1-wrist", {"arm1": "left"}) == "left-wrist"


def test_setup_takes_the_answers_it_is_given(monkeypatch):
    monkeypatch.setattr(service, "gstreamer_python", lambda: "/usr/bin/python3")
    answers = iter(["right", "left"])
    config = hostcli.build_config(setup_arguments(name="bench", camera=["top=1-3.2"], max_velocity=2.0),
                                  lambda question, default: next(answers))
    assert [(a.name, a.hand, a.port) for a in config.arms] == [("left", "right", 8701), ("right", "left", 8702)]
    assert config.cameras == {"top": "1-3.2"} and config.camera_port == 8710 and config.max_velocity == 2.0
    assert config.address == "127.0.0.1" and config.sim


def test_setup_refuses_what_cannot_work(monkeypatch):
    default = lambda question, default: default   # noqa: E731
    with pytest.raises(StateError, match="IPv4"):
        hostcli.build_config(setup_arguments(address="robot.local"), default)
    with pytest.raises(StateError, match="two arms"):
        hostcli.build_config(setup_arguments(arm=["a", "b", "c"]), default)
    with pytest.raises(StateError, match="controller"):
        hostcli.build_config(setup_arguments(arm=["a:left", "b:left"]), default)
    with pytest.raises(StateError, match="usable name"):
        hostcli.build_config(setup_arguments(arm=["my arm"]), default)
    with pytest.raises(StateError, match="NAME=USB_PORT"):
        hostcli.build_config(setup_arguments(camera=["top=/dev/video0"]), default)
    monkeypatch.setattr(service, "gstreamer_python", lambda: "/usr/bin/python3")
    with pytest.raises(StateError, match="two cameras are named top"):
        hostcli.build_config(setup_arguments(camera=["top=1-2", "top=1-3"]), default)
    with pytest.raises(StateError, match="same USB port"):
        hostcli.build_config(setup_arguments(camera=["top=1-2", "side=1-2"]), default)
    monkeypatch.setattr(hostcli, "tailnet_address", lambda: None)
    monkeypatch.setattr(hostcli, "rig_arms_and_cameras", lambda: (["left"], {}))
    with pytest.raises(StateError, match="Tailscale"):
        hostcli.build_config(setup_arguments(sim=False), default)


def test_setup_without_gstreamer_leaves_the_cameras_out(monkeypatch, capsys):
    monkeypatch.setattr(service, "gstreamer_python", lambda: None)
    config = hostcli.build_config(setup_arguments(camera=["top=1-3.2"]), lambda question, default: default)
    assert config.cameras == {} and "GStreamer" in capsys.readouterr().err


def test_setup_saves_and_pair_prints_the_command_to_type(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(service, "has_systemd", lambda: False)
    store = RobotStore(tmp_path)
    port = free_port()
    assert hostcli.command(setup_arguments(action="setup", name="bench", port=port), store) == 0
    assert "mm host pair" in capsys.readouterr().out and store.load().name == "bench"
    assert hostcli.command(SimpleNamespace(action="pair"), store) == 0
    out, err = capsys.readouterr()
    code = out.split("Pairing code: ")[1].split()[0]
    assert f"mm pair 127.0.0.1:{port} {code}" in out and "not answering" in err
    assert store.redeem(code, "laptop", "")
    for action in ("stop", "start", "uninstall"):
        assert hostcli.command(SimpleNamespace(action=action, disable=False), store) == 1
    assert capsys.readouterr().err.count("mm host run") == 2


def test_pair_on_the_usual_port_leaves_the_port_out(tmp_path, capsys):
    store = RobotStore(tmp_path)
    store.save(RobotConfig("bench", "127.0.0.1", arms=[ArmEntry("left", "left", free_port())]))
    assert hostcli.command(SimpleNamespace(action="pair"), store) == 0
    out = capsys.readouterr().out
    assert f"mm pair 127.0.0.1 {out.split('Pairing code: ')[1].split()[0]}" in out


def test_the_foreground_launcher_does_not_start_beside_a_running_service(robot, capsys):
    assert hostcli.command(SimpleNamespace(action="run"), robot.store) == 1
    assert "already running here: front door, arm left" in capsys.readouterr().err


def test_setup_refuses_an_address_of_another_computer(tmp_path, capsys):
    store = RobotStore(tmp_path)
    assert hostcli.command(setup_arguments(action="setup", address="192.0.2.7"), store) == 1
    assert "not an address of this computer" in capsys.readouterr().err and not store.config_path.exists()


# ── the service's life: nothing is replaced, stopped or started over an arm that holds ──
class Systemd:
    """What the commands ask systemd to do, in order, with the configuration on disk at that moment."""

    def __init__(self, monkeypatch, store):
        self.calls, self.lingering, self.units = [], True, {}
        monkeypatch.setattr(service, "has_systemd", lambda: True)
        monkeypatch.setattr(service, "enable_linger", lambda: self.lingering)
        monkeypatch.setattr(service, "loaded_units", lambda: self.units)
        monkeypatch.setattr(service, "stop", lambda: self.calls.append(self.stop_line(store)) or self.stopped())
        monkeypatch.setattr(service, "install", lambda config, _: self.calls.append(f"install {config.name}"))
        monkeypatch.setattr(service, "disable", lambda: self.calls.append("disable"))
        monkeypatch.setattr(service, "ask_again_to_stop", lambda: self.calls.append("ask again"))
        monkeypatch.setattr(service, "systemctl", lambda *args, **_: self.calls.append(" ".join(args)))
        monkeypatch.setattr(service, "unit_dir", lambda: store.root / "units")
        self.stopped = lambda: None

    @staticmethod
    def stop_line(store):
        try:
            return f"stop {store.load().name}"
        except StateError:
            return "stop"


@pytest.fixture
def old(tmp_path, upstream, monkeypatch):
    """A robot computer set up earlier, with its one arm's host answering."""
    store = RobotStore(tmp_path)
    store.save(RobotConfig("old", "127.0.0.1", free_port(), [ArmEntry("left", "left", upstream.port)], sim=True))
    systemd = Systemd(monkeypatch, store)
    systemd.stopped = upstream.close
    return SimpleNamespace(store=store, systemd=systemd, arm=upstream)


def set_up_again(old, **changes):
    arguments = setup_arguments(**{"action": "setup", "name": "new", "port": free_port(), "no_start": False, **changes})
    return hostcli.command(arguments, old.store)


def test_setup_stops_what_runs_before_it_replaces_the_configuration(old):
    assert set_up_again(old) == 0
    assert old.systemd.calls == ["stop old", "install new"] and old.store.load().name == "new"


def test_setup_changes_nothing_while_an_arm_holds_torque_or_may(old, capsys):
    old.arm.status["torque"] = "on"
    assert set_up_again(old) == 1
    assert "torque is ON for left" in capsys.readouterr().err
    old.arm.status = {"detail": "starting"}
    old.systemd.units = {service.arm_unit("left"): "active"}
    assert set_up_again(old) == 1
    assert "not known to be off for left" in capsys.readouterr().err
    assert old.systemd.calls == [] and old.store.load().name == "old"


def test_setup_changes_nothing_under_a_running_foreground_launcher(old, capsys):
    with locked(old.store.root / "foreground", wait=False):
        assert set_up_again(old) == 1
        assert hostcli.command(SimpleNamespace(action="run"), old.store) == 1
    err = capsys.readouterr().err
    assert "`mm host run` is running on this computer" in err and "already running" in err
    assert old.systemd.calls == [] and old.store.load().name == "old"


def test_motors_that_did_not_confirm_get_a_warning_and_the_host_may_be_stopped(old, capsys):
    old.arm.status["unconfirmed_motors"] = [3]
    assert set_up_again(old) == 0
    assert "Do not cut its power unsupported" in capsys.readouterr().err
    assert old.systemd.calls == ["stop old", "install new"]


def test_setup_that_is_not_to_start_does_not_leave_the_old_service_to_start_at_boot(old):
    assert set_up_again(old, no_start=True) == 0
    assert old.systemd.calls == ["stop old", "disable"] and old.store.load().name == "new"


def test_a_configuration_that_cannot_be_read_is_replaced_once_systemd_shows_nothing_of_it_runs(old, capsys):
    old.store.config_path.write_text("arms: [")
    old.systemd.stopped = lambda: None
    monkeypatch_stop = old.systemd.calls
    assert set_up_again(old) == 0
    assert "cannot be read and is replaced" in capsys.readouterr().err
    assert monkeypatch_stop == ["stop", "install new"] and old.store.load().name == "new"


def test_an_arm_that_cannot_be_asked_holds_nothing_once_its_unit_has_stopped(old):
    old.arm.status = {"detail": "starting"}
    old.systemd.units = {service.arm_unit("left"): "failed"}
    assert set_up_again(old) == 0 and old.store.load().name == "new"


def test_a_host_that_may_power_an_arm_needs_services_that_outlive_a_logout(old, capsys):
    old.systemd.lingering = False
    assert set_up_again(old) == 1
    assert "enable-linger" in capsys.readouterr().err
    assert hostcli.command(SimpleNamespace(action="start"), old.store) == 1
    assert "enable-linger" in capsys.readouterr().err
    assert old.systemd.calls == [] and old.store.load().name == "old"
    assert set_up_again(old, view_only=True) == 0


def test_stop_start_and_uninstall_refuse_while_an_arm_holds_torque(old, capsys):
    old.arm.status["torque"] = "on"
    for action in ("stop", "start", "uninstall"):
        assert hostcli.command(SimpleNamespace(action=action, disable=False), old.store) == 1
        assert "mm host park" in capsys.readouterr().err
    assert old.systemd.calls == []
    old.arm.status["torque"] = "off"
    assert hostcli.command(SimpleNamespace(action="stop", disable=True), old.store) == 0
    assert hostcli.command(SimpleNamespace(action="start"), old.store) == 0
    assert old.systemd.calls == ["stop old", "disable", "stop old", "install old"]


def test_status_tells_a_stopped_arm_from_one_waiting_for_its_motors(old, capsys, monkeypatch):
    unit = service.arm_unit("left")
    monkeypatch.setattr(service, "last_error", lambda unit: "no gs_usb adapter with serial 0027")
    monkeypatch.setattr(service, "lingers", lambda: True)
    old.arm.close()
    for state, said in (("inactive", "arm left      stopped"), ("failed", "arm left      ended: no gs_usb adapter"),
                        ("activating", "arm left      waiting for the arm, trying again every few seconds: no gs_usb")):
        monkeypatch.setattr(service, "unit_states", lambda config: {service.DOOR_UNIT: "inactive", unit: state})  # noqa: B023
        assert hostcli.command(SimpleNamespace(action="status", json=False), old.store) == 0
        out = capsys.readouterr().out
        assert said in out and "front door    not running" in out


def test_park_on_the_robot_counts_motors_that_did_not_confirm_as_a_failure(old, capsys, monkeypatch):
    asked = []
    monkeypatch.setattr("builtins.input", lambda prompt: asked.append(prompt) or "clear")
    old.arm.status["torque"] = "on"
    assert hostcli.command(SimpleNamespace(action="park"), old.store) == 0
    assert "left will move back to rest" in asked[0] and "left: at rest, torque off" in capsys.readouterr().out
    assert hostcli.command(SimpleNamespace(action="park"), old.store) == 0 and len(asked) == 1
    old.arm.status["torque"] = "on"
    old.arm.stop_answer = {"unconfirmed_motors": [3]}
    assert hostcli.command(SimpleNamespace(action="park"), old.store) == 1
    out = capsys.readouterr().out
    assert "left: motors [3] did NOT confirm torque off" in out and "left: at rest" not in out
    assert old.systemd.calls == ["ask again"] * 3


def test_an_arm_held_by_torque_the_service_did_not_turn_on_is_not_called_parked(old, capsys, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("nothing here can be parked"))
    old.arm.status["unconfirmed_motors"] = [2, 3]
    assert hostcli.command(SimpleNamespace(action="park"), old.store) == 1
    out, err = capsys.readouterr()
    assert "Do not cut its power unsupported" in err and "metal-arm rest" in err and "left: at rest" not in out + err
    assert old.arm.asked("POST") == []


def test_a_park_confirmed_for_an_earlier_setup_moves_nothing(old, capsys, monkeypatch):
    other = Upstream()
    other.status["torque"] = "on"

    def set_up_meanwhile(prompt):
        old.store.save(RobotConfig("old", "127.0.0.1", old.store.load().port, [ArmEntry("left", "left", other.port)]))
        return "clear"
    monkeypatch.setattr("builtins.input", set_up_meanwhile)
    old.arm.status["torque"] = "on"
    try:
        assert hostcli.command(SimpleNamespace(action="park"), old.store) == 1
        assert "set up again while the question stood" in capsys.readouterr().err
        assert old.arm.asked("POST") == [] and other.asked("POST") == []
    finally:
        other.close()


def test_setup_that_runs_out_of_answers_changes_nothing(old, capsys, monkeypatch):
    def nobody(prompt):
        raise EOFError
    monkeypatch.setattr("builtins.input", nobody)
    monkeypatch.setattr(hostcli.sys.stdin, "isatty", lambda: True, raising=False)
    assert set_up_again(old, yes=False) == 1
    assert "the input ended" in capsys.readouterr().err and old.store.load().name == "old"


def test_park_on_the_robot_without_an_answer_moves_nothing(old, capsys, monkeypatch):
    def nobody(prompt):
        raise EOFError
    monkeypatch.setattr("builtins.input", nobody)
    old.arm.status["torque"] = "on"
    assert hostcli.command(SimpleNamespace(action="park"), old.store) == 1
    assert old.arm.asked("POST") == []
    old.arm.close()
    assert hostcli.command(SimpleNamespace(action="park"), old.store) == 0
    assert "no program is running for it" in capsys.readouterr().err


# ── the operator computer ──
def test_a_robot_paired_again_replaces_its_entry(tmp_path):
    store = OperatorStore(tmp_path)
    with pytest.raises(StateError, match="mm pair"):
        store.find()
    store.add(PairedRobot("id1", "bench", "100.64.0.1", 8700, "old"))
    store.add(PairedRobot("id1", "bench", "100.64.0.9", 8700, "new"))
    assert [(r.address, r.token) for r in store.robots()] == [("100.64.0.9", "new")]
    store.add(PairedRobot("id2", "field", "100.64.0.2", 8700, "t"))
    with pytest.raises(StateError, match="bench, field"):
        store.find()
    assert store.find("field").id == "id2" and store.path.stat().st_mode & 0o077 == 0
    assert store.remove("bench") and not store.remove("bench")


def run(action, tmp_path, **arguments):
    defaults = dict(robot=None, json=False, name=None, port=None, address=None)
    return action(OperatorStore(tmp_path / "operator-computer"), SimpleNamespace(**{**defaults, **arguments}))


def test_pairing_from_the_command_line_and_checking_the_robot(robot, tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(operatorcli, "headset_state", lambda: ("ok", "connected over USB"))
    code = robot.store.open_pairing()
    assert run(operatorcli.pair, tmp_path, address=f"127.0.0.1:{robot.config.port}", code=spoken_code(code)) == 0
    assert "paired with bench" in capsys.readouterr().out
    assert run(operatorcli.robots, tmp_path) == 0
    assert "reachable" in capsys.readouterr().out
    with pytest.raises(StateError, match="not open"):
        run(operatorcli.pair, tmp_path, address=f"127.0.0.1:{robot.config.port}", code=code)


def test_pairing_with_something_that_is_not_a_robot_is_refused(upstream, tmp_path):
    with pytest.raises(StateError, match="not a robot"):
        run(operatorcli.pair, tmp_path, address=f"127.0.0.1:{upstream.port}", code="2" * 12)
    with pytest.raises(StateError, match="no robot answers"):
        run(operatorcli.pair, tmp_path, address=f"127.0.0.1:{free_port()}", code="2" * 12)
    for address in ("127.0.0.1:70000", ":8700"):
        with pytest.raises(StateError, match="not an address"):
            run(operatorcli.pair, tmp_path, address=address, code="2" * 12)


def test_the_operators_token_goes_to_the_robot_directly_and_nowhere_a_redirect_points(upstream, sender, monkeypatch):
    for variable in ("http_proxy", "HTTP_PROXY", "all_proxy"):
        monkeypatch.setenv(variable, f"http://127.0.0.1:{sender.port}")
    upstream.elsewhere = f"http://127.0.0.1:{sender.port}/v1/status"
    client = operatorcli.RobotClient(f"http://127.0.0.1:{upstream.port}", "paired-token")
    assert client._get("/v1/status")["torque"] == "off"
    with pytest.raises(StationError) as e:
        client._get("/v1/elsewhere")
    assert e.value.status == 307 and sender.seen == []
    with pytest.raises(OSError):
        operatorcli.DIRECT.open(f"http://127.0.0.1:{upstream.port}/v1/elsewhere", timeout=5)
    assert sender.seen == []


def test_an_answer_cut_short_is_an_unreachable_robot_not_a_traceback():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)

        def cut_short():
            connection, _ = listener.accept()
            connection.recv(4096)
            connection.sendall(b"HTTP/1.1 200 OK\r\nContent-Length: 100\r\n\r\n{")
            connection.close()
        threading.Thread(target=cut_short, daemon=True).start()
        with pytest.raises(StationError, match="cannot reach"):
            operatorcli.RobotClient(f"http://127.0.0.1:{listener.getsockname()[1]}", "")._get(WELL_KNOWN)


def test_another_computer_at_the_robots_address_never_sees_the_token(robot, upstream, tmp_path):
    paired = robot.paired(robot.pair())
    assert operatorcli.reach(paired).token == paired.token
    with pytest.raises(StateError, match="is not bench"):
        operatorcli.reach(PairedRobot("another-id", "bench", "127.0.0.1", robot.config.port, paired.token))
    with pytest.raises(StateError, match="--address"):
        operatorcli.reach(PairedRobot(paired.id, "bench", "127.0.0.1", free_port(), paired.token))
    store = OperatorStore(tmp_path / "operator-computer")
    store.add(PairedRobot(paired.id, "bench", "127.0.0.1", upstream.port, paired.token))
    with pytest.raises(StateError, match="is not bench"):
        run(operatorcli.park, tmp_path)
    assert run(operatorcli.check, tmp_path, seconds=0.1) == 1
    assert run(operatorcli.unpair, tmp_path, name="bench") == 0
    assert upstream.asked() == [WELL_KNOWN] * 3 and [token for _, _, token, _ in upstream.seen] == [None] * 3


def test_a_moved_robot_is_found_again_by_its_id(robot, tmp_path, capsys):
    store = OperatorStore(tmp_path / "operator-computer")
    store.add(PairedRobot(robot.store.robot_id(), "bench", "192.0.2.1", 8700, robot.pair()))
    assert run(operatorcli.robots, tmp_path, name="bench", address=f"127.0.0.1:{robot.config.port}") == 0
    assert store.find().address == "127.0.0.1" and store.find().port == robot.config.port


def test_unpairing_tells_the_robot(robot, tmp_path, capsys):
    store = OperatorStore(tmp_path / "operator-computer")
    store.add(PairedRobot(robot.store.robot_id(), "bench", "127.0.0.1", robot.config.port, robot.pair()))
    assert run(operatorcli.unpair, tmp_path, name="bench") == 0
    assert store.robots() == [] and robot.store.clients() == []


def test_the_link_is_measured_on_one_open_connection(robot):
    times = operatorcli.measure_link(robot.paired(""), seconds=0.5, rate=40)
    assert len(times) == 20 and operatorcli.percentile(times, .99) < 50
    assert len(robot.connections) == 1


def test_check_reports_each_arm_and_a_link_that_drops(two_arms, tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(operatorcli, "headset_state", lambda: ("ok", "connected over USB"))
    assert run(operatorcli.check, tmp_path, seconds=0.1) == 0
    out = capsys.readouterr().out
    assert "arm left" in out and "arm right" in out and "torque off" in out and "FAIL" not in out
    two_arms.right.status["unconfirmed_motors"] = [3]
    two_arms.left.close()

    def dropped(robot, seconds):
        raise ConnectionResetError("the link went down")
    monkeypatch.setattr(operatorcli, "measure_link", dropped)
    assert run(operatorcli.check, tmp_path, seconds=0.1) == 1
    out = capsys.readouterr().out
    assert "FAIL  link" in out and "FAIL  arm left" in out and "FAIL  arm right" in out and "did not confirm" in out


def test_park_moves_only_the_arms_the_operator_was_asked_about(two_arms, tmp_path, capsys, monkeypatch):
    two_arms.left.status["torque"] = "on"

    def clear(prompt):
        assert prompt.startswith("left will move back to rest")
        two_arms.right.status["torque"] = "on"       # powered by someone else while the question stood
        return "clear"
    monkeypatch.setattr("builtins.input", clear)
    assert run(operatorcli.park, tmp_path) == 0
    assert "left: at rest, torque off" in capsys.readouterr().out
    assert two_arms.left.asked("POST") == ["/v1/stop"] and two_arms.right.asked("POST") == []


def test_a_park_that_did_not_end_with_torque_off_everywhere_fails(two_arms, tmp_path, capsys, monkeypatch):
    monkeypatch.setattr("builtins.input", lambda prompt: "clear")
    two_arms.left.status["torque"] = two_arms.right.status["torque"] = "on"
    two_arms.right.stop_answer = {"unconfirmed_motors": [3]}
    assert run(operatorcli.park, tmp_path) == 1
    out, err = capsys.readouterr()
    assert "left: at rest, torque off" in out and "right: motors [3] did NOT confirm torque off" in err
    assert "right: at rest" not in out + err
    two_arms.left.status["torque"] = "on"
    two_arms.left.close()
    assert run(operatorcli.park, tmp_path) == 1
    assert "left: NOT parked" in capsys.readouterr().err


def test_park_without_an_answer_moves_nothing(two_arms, tmp_path, monkeypatch):
    def nobody(prompt):
        raise EOFError
    monkeypatch.setattr("builtins.input", nobody)
    two_arms.left.status["torque"] = "on"
    assert run(operatorcli.park, tmp_path) == 1 and two_arms.left.asked("POST") == []


def test_the_headset_check_says_what_to_do(monkeypatch):
    monkeypatch.setattr(operatorcli.shutil, "which", lambda name: None)
    assert operatorcli.headset_state()[0] == "fail"
    monkeypatch.setattr(operatorcli.shutil, "which", lambda name: "/usr/bin/adb")
    for listed, level, word in (("1WMHH000X00000\tdevice\n", "ok", "connected"),
                                ("1WMHH000X00000\tunauthorized\n", "warn", "Allow"), ("", "warn", "plug it in")):
        monkeypatch.setattr(operatorcli.subprocess, "run", lambda *a, **k: SimpleNamespace(
            stdout="List of devices attached\n" + listed))   # noqa: B023
        state = operatorcli.headset_state()
        assert state[0] == level and word in state[1]
