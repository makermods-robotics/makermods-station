import argparse
import struct

import pytest

from makermods_station.media import rtcp, stun
from makermods_station.media.auth import is_authorized, load_token
from makermods_station.media.bitrate import (RTX_SHARE, BitrateController, SendBudget, per_camera_limit, wire_bits)
from makermods_station.media.devices import (EXPOSURE_DYNAMIC_FRAMERATE, ExposureGuard, capture_node, usb_cameras,
                                              usb_port_of)
from makermods_station.media.options import bind_address, camera_spec, parse_args
from makermods_station.media.sdp import OfferError, Track, Transport, build_answer, parse_offer

REQUIRED = ["--bind", "100.64.0.1", "--token-file", "token", "--camera", "top=1-2.2.3"]


def add_node(sysfs, name, interface, index):
    device = sysfs.parent / "devices" / interface
    device.mkdir(parents=True, exist_ok=True)
    entry = sysfs / name
    entry.mkdir(parents=True)
    (entry / "device").symlink_to(device)
    (entry / "index").write_text(f"{index}\n")


def test_capture_node_matches_port_and_skips_metadata(tmp_path):
    sysfs = tmp_path / "class"
    add_node(sysfs, "video0", "1-2.2.1:1.0", 0)
    add_node(sysfs, "video4", "1-2.2.3:1.0", 1)
    add_node(sysfs, "video5", "1-2.2.3:1.0", 0)
    assert capture_node("1-2.2.3", sysfs) == "/dev/video5"
    assert capture_node("1-2.2.1", sysfs) == "/dev/video0"


def test_capture_node_ignores_absent_ports_and_prefixes(tmp_path):
    sysfs = tmp_path / "class"
    add_node(sysfs, "video0", "1-2.2.31:1.0", 0)
    assert capture_node("1-2.2.3", sysfs) is None
    assert capture_node("1-2.2", sysfs) is None
    assert capture_node("1-2.2.3", tmp_path / "missing") is None


def test_usb_cameras_are_listed_by_port_with_the_name_they_report(tmp_path):
    sysfs = tmp_path / "class"
    add_node(sysfs, "video0", "3-2:1.0", 0)
    add_node(sysfs, "video1", "3-2:1.0", 1)
    add_node(sysfs, "video2", "1-3.2:1.0", 0)
    add_node(sysfs, "video9", "platform-encoder", 0)
    for name, label in (("video0", "USB Camera: USB Camera"), ("video1", "USB Camera: USB Camera"),
                        ("video2", "HD Webcam"), ("video9", "encoder")):
        (sysfs / name / "name").write_text(label + "\n")
    assert usb_cameras(sysfs) == [("3-2", "USB Camera"), ("1-3.2", "HD Webcam")]


def test_a_link_to_a_camera_gives_its_usb_port(tmp_path):
    sysfs = tmp_path / "class"
    add_node(sysfs, "video4", "3-4:1.0", 0)
    node = tmp_path / "dev" / "video4"
    node.parent.mkdir()
    node.touch()
    link = tmp_path / "by-path" / "platform-usb-0:4:1.0-video-index0"
    link.parent.mkdir()
    link.symlink_to(node)
    assert usb_port_of(str(link), sysfs) == "3-4"
    assert usb_port_of(str(tmp_path / "by-path" / "unplugged"), sysfs) is None


def test_exposure_guard_keeps_the_first_reading_and_restores_it():
    values = {"/dev/video0": 1}
    guard = ExposureGuard(read=lambda node, control: values[node],
                          write=lambda node, control, value: values.__setitem__(node, value),
                          find=lambda usb_path: "/dev/video0")
    guard.force_full_rate("1-2", "/dev/video0")
    guard.force_full_rate("1-2", "/dev/video0")
    assert values["/dev/video0"] == 0
    guard.restore()
    assert values["/dev/video0"] == 1
    guard.force_full_rate("1-2", "/dev/video0")
    assert values["/dev/video0"] == 1


def test_exposure_guard_restores_the_others_when_one_is_unplugged():
    written = []
    guard = ExposureGuard(read=lambda node, control: 1,
                          write=lambda node, control, value: written.append((node, control, value)),
                          find=lambda usb_path: {"1-3": "/dev/video2"}.get(usb_path))
    guard.force_full_rate("1-2", "/dev/video0")
    guard.force_full_rate("1-3", "/dev/video2")
    written.clear()
    guard.restore()
    assert written == [("/dev/video2", EXPOSURE_DYNAMIC_FRAMERATE, 1)]


def test_token(tmp_path):
    path = tmp_path / "token"
    path.write_text("0123456789abcdef\n")
    token = load_token(path)
    assert is_authorized("Bearer 0123456789abcdef", token)
    assert not is_authorized("Bearer 0123456789abcdeX", token)
    assert not is_authorized("Basic 0123456789abcdef", token)
    assert not is_authorized("Bearer é", token)
    assert not is_authorized("", token)
    assert not is_authorized(None, token)


@pytest.mark.parametrize("content", ["", "short", "two words in a long token"])
def test_weak_token_file_is_refused(tmp_path, content):
    path = tmp_path / "token"
    path.write_text(content)
    with pytest.raises(ValueError):
        load_token(path)


def test_arguments():
    options = parse_args([*REQUIRED, "--camera", "wrist=1-2.2.1", "--bitrate", "1.5"])
    assert [camera.name for camera in options.cameras] == ["top", "wrist"]
    assert options.bitrate == 1_500_000
    assert (options.port, options.media_port) == (8710, 8711)
    assert not options.full_rate


@pytest.mark.parametrize("extra", [["--camera", "top=1-9"], ["--camera", "other=1-2.2.3"],
                                   ["--min-bitrate", "2"], ["--port", "80"]])
def test_conflicting_arguments(extra):
    with pytest.raises(SystemExit):
        parse_args([*REQUIRED, *extra])


@pytest.mark.parametrize("address", ["0.0.0.0", "::", "224.0.0.1", "example"])
def test_wildcard_bind_is_refused(address):
    with pytest.raises(argparse.ArgumentTypeError):
        bind_address(address)


@pytest.mark.parametrize("text", ["top", "top=/dev/video0", "=1-2", "a b=1-2", "top=1-2.2.3:1.0"])
def test_camera_spec_takes_only_usb_paths(text):
    with pytest.raises(argparse.ArgumentTypeError):
        camera_spec(text)


def test_bitrate_falls_only_on_sustained_loss_and_recovers():
    controller = BitrateController(1_000_000, 300_000)
    assert controller.update(0.2, 0.04) == 1_000_000
    for _ in range(10):
        controller.update(0.0, 0.04)
    assert controller.bitrate == 1_000_000
    for _ in range(3):
        controller.update(0.2, 0.04)
    assert controller.bitrate == 800_000
    for _ in range(60):
        controller.update(0.2, 0.04)
    assert controller.bitrate == 300_000
    for _ in range(300):
        controller.update(0.0, 0.04)
    assert controller.bitrate == 1_000_000


def test_bitrate_reacts_to_delay_growth_but_not_spikes():
    controller = BitrateController(1_000_000, 300_000)
    for index in range(40):
        controller.update(0.0, 0.17 if index % 4 == 0 else 0.04)
    assert controller.bitrate == 1_000_000
    for _ in range(8):
        controller.update(0.0, 0.2)
    assert controller.bitrate < 1_000_000


def test_send_budget_never_exceeds_the_cap():
    cap = 2_000_000
    budget = SendBudget(cap)
    frame, sent, seconds = 12_000, 0, 20
    for tick in range(seconds * 100):
        if budget.admit_frame(frame, tick / 100):
            sent += wire_bits(frame)
    assert sent <= cap * (1 - RTX_SHARE) * (seconds + 0.5)
    assert sent > cap * (1 - RTX_SHARE) * seconds * 0.9
    assert sum(budget.admit_retransmission(0.0) for _ in range(1000)) * 8 * 1100 <= cap * RTX_SHARE


def test_per_camera_limit_leaves_room_under_the_cap():
    assert 3 * per_camera_limit(5_000_000, 3) < 5_000_000 * (1 - RTX_SHARE)


def offer(sections=2):
    media = "".join(f"""m=video 9 UDP/TLS/RTP/SAVPF 96 97 102 103 108 109
a=ice-ufrag:abcd
a=ice-pwd:secretsecretsecretsecret
a=fingerprint:sha-256 aa:bb
a=mid:{mid}
a=rtpmap:96 VP8/90000
a=rtpmap:97 rtx/90000
a=fmtp:97 apt=96
a=rtpmap:102 H264/90000
a=fmtp:102 level-asymmetry-allowed=1;packetization-mode=0;profile-level-id=42e01f
a=rtpmap:108 H264/90000
a=fmtp:108 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f
a=rtpmap:109 rtx/90000
a=fmtp:109 apt=108
""" for mid in range(sections))
    return ("v=0\n" + media).replace("\n", "\r\n")


def test_offer_selects_constrained_baseline_mode_1():
    parsed = parse_offer(offer())
    assert (parsed.h264_pt, parsed.rtx_pt) == (108, 109)
    assert parsed.mids == ("0", "1")
    assert parsed.fingerprint == "AA:BB"


def test_answer_has_one_section_per_camera():
    tracks = [Track("top", 11, 12), Track("wrist", 21, 22)]
    transport = Transport("100.64.0.1", 8711, "uf", "pw", "CC:DD")
    answer = build_answer(parse_offer(offer()), transport, tracks)
    assert answer.count("m=video 8711 UDP/TLS/RTP/SAVPF 108 109") == 2
    assert "a=ssrc-group:FID 21 22" in answer
    assert "extmap" not in answer
    with pytest.raises(OfferError):
        build_answer(parse_offer(offer(1)), transport, tracks)


def test_cameras_must_share_their_payload_types():
    first, second = offer().split("m=video")[1:]
    with pytest.raises(OfferError):
        parse_offer("v=0\r\nm=video" + first + "m=video" + second.replace("108", "118").replace("109", "119"))


@pytest.mark.parametrize("text", ["", "v=0", "m=audio 9 x 0", offer().replace("H264", "VP9")])
def test_unusable_offer(text):
    with pytest.raises(OfferError):
        parse_offer(text)


def binding_request(username=b"local:remote", password="password", nominated=True):
    attributes = stun._attribute(stun.USERNAME, username)
    if nominated:
        attributes += stun._attribute(stun.USE_CANDIDATE, b"")
    message = stun.HEADER.pack(stun.BINDING_REQUEST, len(attributes) + 24, stun.MAGIC_COOKIE, b"t" * 12) + attributes
    return message + stun._attribute(stun.MESSAGE_INTEGRITY, stun._integrity(message, password))


def test_stun_accepts_only_signed_requests_for_this_session():
    request = stun.parse_binding_request(binding_request(), "local:remote", "password")
    assert request is not None and request.nominated
    assert stun.parse_binding_request(binding_request(password="wrong"), "local:remote", "password") is None
    assert stun.parse_binding_request(binding_request(username=b"x:y"), "local:remote", "password") is None
    assert stun.parse_binding_request(binding_request()[:-30], "local:remote", "password") is None
    assert stun.parse_binding_request(b"\x80" * 40, "local:remote", "password") is None


def test_stun_integrity_matches_the_rfc5769_sample():
    sample = bytes.fromhex(
        "000100582112a442b7e7a701bc34d686fa87dfae802200105354554e207465737420636c69656e74002400046e0001ff"
        "80290008932ff9b151263b36000600096576746a3a68367659202020"
        "000800149aeaa70cbfd8cb56781ef2b5b2d3f249c1b571a280280004e57a3bcf")
    assert stun.parse_binding_request(sample, "evtj:h6vY", "VOkJxbRl1RmTxUk/WvJxBt") is not None


def test_stun_response_carries_the_mapped_address():
    request = stun.BindingRequest(b"t" * 12, False)
    response = stun.binding_success(request, ("192.0.2.1", 32853), "password")
    kind, length, _, transaction = stun.HEADER.unpack_from(response)
    assert (kind, length, transaction) == (stun.BINDING_SUCCESS, len(response) - 20, b"t" * 12)
    assert response[20:32] == bytes.fromhex("00200008" "0001a147" "e112a643")


def test_rtcp_feedback():
    unix_time = 1_800_000_000.0
    now = int((unix_time + rtcp.NTP_EPOCH_OFFSET) * 65536) & 0xFFFFFFFF
    last_sr, delay = (now - 65536) & 0xFFFFFFFF, 62259
    report = struct.pack("!BBHIIIIIII", 0x81, 201, 7, 1, 77, 64 << 24 | 5, 0, 0, last_sr, delay)
    nack = struct.pack("!BBHIII", 0x81, 205, 3, 1, 77, 0)
    pli = struct.pack("!BBHII", 0x81, 206, 2, 1, 88)
    feedback = rtcp.parse_feedback(report + nack + pli, unix_time)
    assert feedback.reports[0].ssrc == 77
    assert feedback.reports[0].loss == 0.25
    assert feedback.reports[0].rtt == pytest.approx(0.05, abs=0.001)
    assert (feedback.nacks, feedback.keyframe_ssrcs) == (1, {88})


@pytest.mark.parametrize("packet", [b"", b"\x81\xc9\x00\xff" + bytes(8), bytes(40)])
def test_malformed_rtcp_is_ignored(packet):
    assert rtcp.parse_feedback(packet, 0.0) == rtcp.Feedback()
