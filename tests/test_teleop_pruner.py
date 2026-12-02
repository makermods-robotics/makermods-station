import time

from makermods_station.teleop import pruner as pruner_mod
from makermods_station.teleop.pruner import Pruner


class Port:
    def __init__(self):
        self.lines, self.broken, self.closed = [], False, False

    def write(self, data):
        if self.broken:
            raise OSError("unplugged")
        self.lines.append(data)

    def close(self):
        self.closed = True


def until(condition, seconds=3.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.005)
    return False


def open_pruner(monkeypatch):
    monkeypatch.setattr(pruner_mod, "RETRY_S", 0.05)
    ports = []

    def opener(_):
        ports.append(Port())
        return ports[-1]

    p = Pruner("x", opener, boot_s=0.0)
    assert until(lambda: p.connected)
    return p, ports


def test_press_release_and_close_always_end_released(monkeypatch):
    p, ports = open_pruner(monkeypatch)
    assert ports[0].lines[0] == b"R0\n"
    p.set(False)
    p.set(True)
    assert until(lambda: p.pressed) and ports[0].lines[-1] == b"R1\n"
    p.set(False)
    assert until(lambda: not p.pressed) and ports[0].lines[-1] == b"R0\n"
    p.set(True)
    assert until(lambda: p.pressed)
    p.close()
    assert ports[0].lines[-1] == b"R0\n" and ports[0].closed


def test_a_press_before_any_release_is_ignored(monkeypatch):
    p, ports = open_pruner(monkeypatch)
    p.set(True)
    time.sleep(0.7)
    assert not p.pressed and b"R1\n" not in ports[0].lines
    p.close()


def test_replugging_while_pulled_does_not_press_again_until_released(monkeypatch):
    p, ports = open_pruner(monkeypatch)
    p.set(False)
    p.set(True)
    assert until(lambda: p.pressed)
    ports[0].broken = True
    assert until(lambda: len(ports) == 2 and p.connected)
    time.sleep(0.7)
    assert not p.pressed and b"R1\n" not in ports[1].lines
    p.set(False)
    p.set(True)
    assert until(lambda: p.pressed)
    p.close()
