"""Offline tests for the plain-English request parser (no viam-server, no Viam SDK).

    python3 tests/test_request_parser.py
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "models"))
from request_parser import colour_words, parse_request, vocabulary  # noqa: E402

# The target props exactly as sim-world configures them.
cfg = json.loads((ROOT / "machine-configs" / "mujoco.json").read_text())
world = next(c for c in cfg["components"] if c["name"] == "sim-world")
PROPS = [p for p in world["attributes"]["props"] if not p.get("fixed")]

CASES = [
    ("could you grab me the hot sauce?", {"hot_sauce"}),
    ("I need the spices please", {"spice_jar"}),
    ("get me the purple box", {"protein_bar_box"}),
    ("HOT SAUCE!!!", {"hot_sauce"}),
    ("the red bottle, please", {"hot_sauce"}),
    ("something hot", {"hot_sauce"}),
    ("can I have the pink jar", {"spice_jar"}),
    ("magenta one", {"spice_jar"}),
    ("a protein bar", {"protein_bar_box"}),
    ("protein_bar_box", {"protein_bar_box"}),
    ("Spice-jar", {"spice_jar"}),
    ("I'd like the sauce.", {"hot_sauce"}),
    # ambiguous: several items named
    ("the hot sauce and the spice jar", {"hot_sauce", "spice_jar"}),
    ("a box of spices", {"spice_jar", "protein_bar_box"}),
    # nothing named
    ("get me something", set()),
    ("", set()),
    ("   ?!  ", set()),
    ("milk please", set()),
    # whole words only: no match inside other words
    ("shotgun barrel jargon boxer", set()),
]


def main():
    print("colour words from config:",
          {p["name"]: colour_words(p["color"]) for p in PROPS})
    fails = 0
    for text, want in CASES:
        got = parse_request(text, PROPS)
        ok = got == want
        fails += not ok
        print(f"{'ok  ' if ok else 'FAIL'} {text!r:42} -> {sorted(got)}")
    assert colour_words([0.8, 0.1, 0.05]) == ["red"]
    assert "pink" in vocabulary(PROPS)["spice_jar"] and "purple" in vocabulary(PROPS)["protein_bar_box"]
    print(f"{len(CASES) - fails}/{len(CASES)} passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
