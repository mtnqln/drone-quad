"""Fail when generic crates name a board, outside the listed exceptions."""
import re
import unittest
from collections import Counter
from pathlib import Path

GENERIC_CRATES = ("vol", "fixed", "drivers", "settings", "simu", "setup", "desktop")
BOARD_PATTERN = re.compile(
    r"\b(?:geprc(?:f405)?|f405|f103|stm32[a-z0-9]*|ares|crossfire|cleanflight)\b|boards/",
    re.IGNORECASE,
)

# Exceptions removed in issue 220. Keep empty so generic crates stay free of board names.
# Maps (path relative to software/, lowercase match) -> count.
EXCEPTIONS = {}


def find_board_mentions(software_dir: Path) -> Counter:
    found: Counter = Counter()
    for crate in GENERIC_CRATES:
        root = software_dir / crate
        for path in sorted(root.rglob("*")):
            if not path.is_file() or path.suffix not in (".rs", ".toml"):
                continue
            if any(part in ("target", "build") for part in path.parts):
                continue
            rel = path.relative_to(software_dir).as_posix()
            text = path.read_text(encoding="utf-8", errors="replace")
            for match in BOARD_PATTERN.findall(text):
                found[(rel, match.lower())] += 1
    return found


def mentions_in_text(text: str) -> list[str]:
    return [m.lower() for m in BOARD_PATTERN.findall(text)]


class GenericCodeHasNoBoards(unittest.TestCase):
    def test_detector_catches_board_names_and_ignores_plain_words(self):
        self.assertEqual(
            mentions_in_text("STM32F405 geprc-f405 ares-crossfire F103 Cleanflight ../boards/x"),
            ["stm32f405", "geprc", "f405", "ares", "crossfire", "f103", "cleanflight", "boards/"],
        )
        self.assertEqual(
            mentions_in_text("compares shares squares prepares firmware hardware software"),
            [],
        )

    def test_no_new_board_mentions_in_generic_crates(self):
        software_dir = Path(__file__).resolve().parent
        found = find_board_mentions(software_dir)
        expected = Counter(EXCEPTIONS)
        unexpected = found - expected
        stale = expected - found
        self.assertEqual(
            unexpected,
            Counter(),
            f"New board mention(s) in generic crates: {dict(unexpected)}",
        )
        self.assertEqual(
            stale,
            Counter(),
            f"Stale exception(s) — remove them from EXCEPTIONS: {dict(stale)}",
        )


if __name__ == "__main__":
    unittest.main()
