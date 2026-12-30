from pathlib import Path

_package_dir = Path(__file__).resolve().parent
ASSET_ROOT = _package_dir if (_package_dir / "config/rebotarm_dm.yaml").is_file() else _package_dir.parent
