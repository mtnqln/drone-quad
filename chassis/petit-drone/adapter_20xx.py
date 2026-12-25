"""Small drone with the 20xx motor mount of ../motors/mounts.yaml. All the rest comes from adapter.py."""
from pathlib import Path
exec(Path(__file__).with_name('adapter.py').read_text())
VERSION='20xx'
