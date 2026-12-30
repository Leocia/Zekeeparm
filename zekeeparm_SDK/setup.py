"""Build hook: bundle config/URDF assets into the wheel at build time.

The single source of truth stays outside the package
(``config/rebotarm_dm.yaml`` and the workspace URDF referenced by its
``urdf_path``). Copying at build time avoids a second, drifting copy in
the source tree; the wheel copy only rewrites ``urdf_path`` to the
in-package location. Gains and every other field are copied verbatim.
"""
from pathlib import Path
import re
import shutil

from setuptools import setup
from setuptools.command.build_py import build_py

ROOT = Path(__file__).resolve().parent


class BuildPyWithAssets(build_py):
    def run(self):
        super().run()
        pkg_dir = Path(self.build_lib) / "zekeeparm_SDK"
        config_src = ROOT / "config" / "rebotarm_dm.yaml"
        if not config_src.is_file():
            raise FileNotFoundError(f"hardware config not found: {config_src}")
        text = config_src.read_text(encoding="utf-8")
        match = re.search(r'^urdf_path:\s*"?([^"\n]+)"?\s*$', text, re.M)
        if match is None:
            raise ValueError("urdf_path missing from config/rebotarm_dm.yaml")
        urdf_src = (ROOT / match.group(1)).resolve()
        if not urdf_src.is_file():
            raise FileNotFoundError(
                f"URDF referenced by config not found: {urdf_src}; "
                "build the wheel from the Zekeeparm workspace checkout"
            )
        (pkg_dir / "config").mkdir(parents=True, exist_ok=True)
        (pkg_dir / "urdf").mkdir(parents=True, exist_ok=True)
        bundled = re.sub(
            r'^urdf_path:.*$',
            'urdf_path: "urdf/sixaxis.urdf"',
            text,
            count=1,
            flags=re.M,
        )
        (pkg_dir / "config" / "rebotarm_dm.yaml").write_text(
            bundled, encoding="utf-8")
        shutil.copyfile(urdf_src, pkg_dir / "urdf" / "sixaxis.urdf")


setup(cmdclass={"build_py": BuildPyWithAssets})
