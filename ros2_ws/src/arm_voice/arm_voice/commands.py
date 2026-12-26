"""Vietnamese sentence -> robot command. No ROS / audio imports, unit-testable."""
import re
import unicodedata
from typing import List, Optional

# YOLO class: words that name it. Add a line here (and in vision.yaml, ibvs.yaml) for a new object.
OBJECTS = {
    "bottle": ["chai", "lọ"],
    "orange": ["cam"],
    "sports ball": ["bóng", "banh"],
}
SPOKEN = {"bottle": "chai", "orange": "quả cam", "sports ball": "quả bóng"}
PICK = ["gắp", "lấy", "nhặt", "cầm"]
STOP = ["dừng", "ngừng", "đứng lại", "thôi"]
NOT = ["không", "đừng", "chưa"]
HOME = ["về nhà", "về home", "home"]
OPEN = ["mở kẹp", "thả ra", "mở tay"]


def hotwords() -> list:
    """Phrases the recogniser should prefer when it is in doubt."""
    things = ["chai", "cái chai", "cam", "quả cam", "trái cam", "bóng", "quả bóng", "trái bóng"]
    return [f"{v} {t}" for v in ("gắp", "lấy") for t in things] + ["về nhà", "về hôm", "dừng lại", "mở kẹp"]


def plain(text: str) -> str:
    """Lower case without accents: 'Gắp quả bóng' -> 'gap qua bong'."""
    t = unicodedata.normalize("NFD", text.lower().replace("đ", "d").replace("Đ", "d"))
    return "".join(c for c in t if unicodedata.category(c) != "Mn")


def _has(text: str, words, fold) -> bool:
    return any(re.search(rf"(?<!\w){re.escape(fold(w))}(?!\w)", text) for w in words)


def parse(text: str, typed: bool = False) -> Optional[str]:
    """'gắp quả cam' -> 'pick orange'; 'stop', 'home', 'open'; None = not a command.
    Picking needs a verb AND exactly one object. typed=True also takes text without accents."""
    fold = plain if typed else (lambda w: unicodedata.normalize("NFC", w.lower()))
    t = fold(text)
    if _has(t, HOME, fold) and not _has(t, STOP + PICK, fold):
        return "home"
    if _has(t, STOP, fold) or (_has(t, NOT, fold) and _has(t, PICK, fold)):
        return "stop"
    if _has(t, PICK, fold):
        found = [cls for cls, words in OBJECTS.items() if _has(t, words, fold)]
        return f"pick {found[0]}" if len(found) == 1 else None
    if _has(t, OPEN, fold):
        return "open"
    return None


# What the recogniser writes instead of the command words ("gắp" is rare in its training speech, it
# comes out as "các", "khắp", "đắp"...). Used only when the WHOLE sentence is that short.
_VERB = r"(gắp|lấy|nhặt|cầm|\w{0,4}[ắáặạ][ptc])"
_KIND = r"(cái|quả|trái|quạt|quà)"
_SOUNDS = {"bottle": r"(chai|chay|trai)", "orange": r"(cam|căm)", "sports ball": r"(bóng|banh)"}


def _clean(text: str) -> str:
    return " ".join(re.sub(r"[^\w\s]", " ", unicodedata.normalize("NFC", text.lower())).split())


def parse_spoken(text: str) -> Optional[str]:
    """Command in a sentence written by the speech recogniser, or None. Only a sentence that is
    nothing but a command counts: the robot must not react to people talking about it."""
    t = _clean(text)
    if len(t.split()) > 7:
        return None
    for cls, word in _SOUNDS.items():
        if re.fullmatch(rf"({_VERB} {word}|({_VERB} )?{_KIND} {word})( đi)?", t):
            return f"pick {cls}"
    if re.fullmatch(r"(đi |quay |trở )?về (nhà|nhạc|home|hôm|không|thăm)( đi| luôn)?|home", t):
        return "home"
    if re.fullmatch(r"(robot )?(dừng|ngừng|rừng|đứng|sừng)( (lại|lạnh|ngay))?( đi)?|\S+ (lại|lạnh)", t):
        return "stop"
    if re.fullmatch(r"mở (kẹp|kẹt|khẹp|kép)", t):
        return "open"
    cmd = parse(t)
    if cmd == "stop":
        return cmd if (_has(t, NOT, str) and _has(t, PICK, str)) or t.startswith("dừng") else None
    return cmd if cmd and cmd.startswith("pick") and t.split()[0] in PICK and len(t.split()) <= 4 else None


def parse_recording(whole: str, sentences: List[str]) -> Optional[str]:
    """Command in one recording (between two presses of m), or None.
    whole = everything as one sentence, sentences = the same cut at the pauses.
    A short recording may be worded freely ("robot ơi lấy cho em quả cam nhé"): the person pressed a
    key to talk to the robot. In a long one only the last sentence that is a command counts."""
    for text in [whole] + sentences[::-1]:
        cmd = parse_spoken(text)
        if cmd:
            return cmd
    t = _clean(whole)
    n = len(t.split())
    if n > 10:
        return None
    cmd = parse(t)
    if cmd or n > 6 or _has(t, NOT, str):
        return cmd
    # the verb was not understood: the object must be what the sentence ends with
    found = [cls for cls, word in _SOUNDS.items() if re.search(rf"\b{word}\b", t)]
    if len(found) == 1 and re.search(rf"\b{_SOUNDS[found[0]]}( (đi|nhé|nha|với|ạ|em))*$", t):
        return f"pick {found[0]}"
    return None


def spoken_name(cmd: str) -> str:
    """'pick orange' -> 'gắp quả cam', to show the person what was understood."""
    verb, _, cls = cmd.partition(" ")
    return f"gắp {SPOKEN.get(cls, cls)}" if verb == "pick" else {"stop": "dừng lại", "home": "về nhà",
                                                               "open": "mở kẹp"}[verb]
