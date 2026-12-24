"""Small drone with the 25xx motor mount of ../motors.yaml. All the rest comes from adapter.py."""
from pathlib import Path
exec(Path(__file__).with_name('adapter.py').read_text())
VERSION='25xx'
