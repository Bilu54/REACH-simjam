"""Turn a shopper's plain-English request into one of REACH's items.

    parse_request("could you grab me the hot sauce?")  -> {"hot_sauce"}
    parse_request("get me something")                 -> set()  (ask which item)

Pure Python, no Viam imports, so it unit-tests offline (tests/test_request_parser.py).
The text is lowercased, punctuation becomes spaces, and each item's name and synonyms
are matched as whole words or phrases. Colour words come from the item's colour in
sim-world's config (see colour_words), so they stay right if a colour changes.
"""

import colorsys
import re
from typing import Dict, Iterable, List, Mapping, Sequence, Set

# Non-colour synonyms per item. Colour words come from the config colours, and
# CONTAINER adds "<colour> <container>" (e.g. "red bottle").
SYNONYMS: Dict[str, List[str]] = {
    "hot_sauce": ["hot sauce", "sauce", "hot"],
    "spice_jar": ["spice jar", "spice", "spices", "jar"],
    "protein_bar_box": ["protein bar box", "protein bar", "protein", "bar", "box"],
}
CONTAINER = {"hot_sauce": "bottle"}

# Hue bands (degrees) -> words a shopper would use for that colour.
_HUE_WORDS = [
    (0, 15, ["red"]), (15, 45, ["orange"]), (45, 70, ["yellow"]), (70, 170, ["green"]),
    (170, 250, ["blue"]), (250, 290, ["purple", "violet"]), (290, 345, ["magenta", "pink"]),
    (345, 361, ["red"]),
]


def colour_words(rgb: Sequence[float]) -> List[str]:
    """Words for an RGB colour (0 to 1), from its hue."""
    h, _, _ = colorsys.rgb_to_hsv(*rgb[:3])
    deg = h * 360.0
    for lo, hi, words in _HUE_WORDS:
        if lo <= deg < hi:
            return list(words)
    return []


def vocabulary(props: Iterable[Mapping]) -> Dict[str, List[str]]:
    """Every phrase that names each item: its name, synonyms and colour words."""
    vocab: Dict[str, List[str]] = {}
    for p in props:
        name = p["name"]
        if name not in SYNONYMS:
            continue
        colours = colour_words(p.get("color", [0.7, 0.7, 0.7]))
        phrases = [name.replace("_", " ")] + SYNONYMS[name] + colours
        if name in CONTAINER:
            phrases += [f"{c} {CONTAINER[name]}" for c in colours]
        vocab[name] = phrases
    return vocab


def normalise(text: str) -> str:
    """Lowercase, punctuation to spaces, single spaces."""
    return " ".join(re.sub(r"[^a-z0-9]+", " ", str(text).lower()).split())


def parse_request(text: str, props: Iterable[Mapping]) -> Set[str]:
    """The set of items the text names. One item: fetch it. None or several: ask."""
    padded = f" {normalise(text)} "
    found = set()
    for name, phrases in vocabulary(props).items():
        if any(f" {phrase} " in padded for phrase in phrases):
            found.add(name)
    return found
