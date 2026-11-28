import pytest

from pavebot import protocol as P


def test_encode_v1_format():
    assert P.pick(12.34, -5, 0, 20).encode() == "PICK;12.3;-5.0;0.0;20.0"
    assert P.place(0, 0, 0, 0).encode() == "PLACE;0.0;0.0;0.0;0.0"
    assert P.hover_pick().encode() == "HOVERPICK"
    assert P.Command("PICK", (-0.04, 0, 0, 0)).encode() == "PICK;0.0;0.0;0.0;0.0"   # no "-0.0"


def test_caps_block_bad_targets():
    with pytest.raises(P.LimitError):
        P.pick(500, 0, 0, 0)           # metres-as-mm style garbage never leaves Python
    with pytest.raises(P.LimitError):
        P.pick(0, 0, 0, 80)            # pick yaw cap 30
    P.place(-101.5, 101.5, 0, 90)      # a normal herringbone neighbour is fine


def test_parse_reply_both_separators():
    r = P.parse_reply("PICK;0\n")
    assert r.cmd == "PICK" and r.ok
    r = P.parse_reply("PICK,1")
    assert not r.ok and r.text == "rejected"
    r = P.parse_reply("REF;0;-718.6;-345.1;-272.4;197.4;-549.2;-443.0")
    assert r.values[0] == -718.6 and len(r.values) == 6


def test_parse_command_and_length():
    c = P.parse_command("PLACE,1,2,3,4")
    assert c.name == "PLACE" and c.values == (1, 2, 3, 4)
    with pytest.raises(P.ProtocolError):
        P.Command("PICK", tuple([1234567.0] * 9)).encode()   # > 80 chars (RAPID string limit)
    with pytest.raises(P.ProtocolError):
        P.Command("FLY").encode()


@pytest.mark.parametrize("a,b", [(0, 0), (90, 90), (-90, 90), (100, -80), (180, 0), (-135, 45)])
def test_norm_yaw(a, b):
    assert P.norm_yaw(a) == pytest.approx(b)
