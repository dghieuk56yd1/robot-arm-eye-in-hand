import pytest

from arm_voice.commands import OBJECTS, hotwords, parse, parse_spoken


@pytest.mark.parametrize("text, cmd", [
    ("gắp chai", "pick bottle"), ("lấy cho tôi quả cam", "pick orange"), ("Gắp quả bóng", "pick sports ball"),
    ("dừng lại", "stop"), ("đừng gắp quả cam", "stop"), ("gắp quả cam dừng", "stop"),
    ("về nhà", "home"), ("về home luôn", "home"), ("mở kẹp", "open"),
    ("quả cam", None), ("gắp", None), ("gắp chai cam", None), ("gắp cái cốc", None), ("", None),
    ("cảm ơn", None), ("gắp cảm", None),
])
def test_spoken(text, cmd):
    assert parse(text) == cmd


def test_typed_without_accents():
    assert parse("gap qua bong", typed=True) == "pick sports ball"
    assert parse("dung lai", typed=True) == "stop"
    assert parse("gap qua bong") is None


def test_hotwords_are_commands():
    assert {parse_spoken(p) for p in hotwords()} == {f"pick {c}" for c in OBJECTS} | {"stop", "home", "open"}


@pytest.mark.parametrize("heard, cmd", [
    # what the recogniser really wrote for the commands
    ("các quả cam", "pick orange"), ("khắp quả bóng", "pick sports ball"), ("hát chay", "pick bottle"),
    ("quả cam", "pick orange"), ("lấy cho tôi chai", "pick bottle"), ("về không", "home"), ("mở kẹt", "open"),
    ("dừng lại", "stop"), ("thơm lạnh", "stop"), ("đừng gắp quả cam", "stop"),
    # ... and for ordinary talk
    ("quả cam này ngon", None), ("chai nước này của ai", None), ("em cảm ơn thầy", None), ("cam", None),
    ("bạn lấy cho mình cái ghế", None), ("cánh tay có năm khớp và một kẹp", None), ("không", None),
    ("robot sẽ gắp quả cam rồi đặt sang bên", None), ("em cho nó gắp chai", None), ("", None),
])
def test_heard(heard, cmd):
    assert parse_spoken(heard) == cmd
