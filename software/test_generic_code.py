"""Fail when generic crates name a board, outside the listed exceptions."""
import re
import unittest
from collections import Counter
from pathlib import Path

GENERIC_CRATES = ("vol", "fixed", "drivers", "settings", "simu", "setup")
BOARD_PATTERN = re.compile(
    r"\b(?:geprc(?:f405)?|f405|f103|stm32[a-z0-9]*|ares|crossfire|cleanflight)\b|boards/",
    re.IGNORECASE,
)

# Current exceptions to remove as product facts move into board folders (issue 220).
# Maps (path relative to software/, lowercase match) -> count.
EXCEPTIONS = {
    ("drivers/src/oneshot125.rs", "stm32f103"): 1,
    ("drivers/src/oneshot125.rs", "stm32"): 1,
    ("drivers/tests/oneshot125.rs", "stm32f103"): 1,
    ("settings/tests/values.rs", "boards/"): 1,
    ("settings/tests/values.rs", "geprc"): 1,
    ("settings/tests/values.rs", "f405"): 1,
    ("setup/Cargo.toml", "boards/"): 1,
    ("setup/Cargo.toml", "geprc"): 1,
    ("setup/Cargo.toml", "f405"): 1,
    ("setup/src/engine.rs", "boards/"): 3,
    ("setup/src/engine.rs", "geprc"): 3,
    ("setup/src/engine.rs", "f405"): 3,
    ("setup/src/serial.rs", "stm32f405"): 1,
    ("setup/src/sim.rs", "boards/"): 3,
    ("setup/src/sim.rs", "geprc"): 3,
    ("setup/src/sim.rs", "f405"): 3,
    ("simu/tests/crossfire.rs", "crossfire"): 1,
}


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
