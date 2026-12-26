"""Build the OEM wheel with the reference code in a private namespace. Run python build_wheel.py wheels."""

import os
from pathlib import Path
import shutil
import sys
import tempfile

import uv_build

ROOT = Path(__file__).resolve().parent


def build_wheel(wheel_directory, config_settings=None, metadata_directory=None):
    """PEP 517 build hook. Bench measurements and input commands stay outside the package."""
    out = Path(wheel_directory).resolve()
    out.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=out) as temp:
        stage = Path(temp)
        dst = stage / "src" / "zeroerr_erob_oem"
        ignore = shutil.ignore_patterns("__pycache__", "*.nbc", "*.nbi", ".cache")
        shutil.copytree(ROOT / "src" / dst.name, dst, ignore=ignore)
        for name in ("engine", "parameters", "assembly"):
            shutil.copytree(ROOT / "reference" / name, dst / name, ignore=ignore)
        for name in ("LICENSE", "NOTICE", "pyproject.toml"):
            shutil.copyfile(ROOT / name, stage / name)
        # Keep the standalone reference runnable as shipped. The wheel namespaces
        # its imports so other projects' top-level 'engine' packages stay independent.
        for p in list((dst / "engine").glob("*.py")) + list((dst / "parameters").glob("*.py")):
            old = p.read_text(encoding="utf-8")
            new = (
                old.replace("from parameters import ", "from ..parameters import ")
                .replace("from parameters.", "from ..parameters.")
                .replace("from engine.runtime.", "from ..engine.runtime.")
            )
            # Environment and cache location belong to the embedding application.
            top_level_settings = (
                'sys.modules.setdefault("_wmi"',
                'os.environ.setdefault("NUMBA_CACHE_DIR"',
                "wp.config.kernel_cache_dir=",
            )
            new = "".join(
                line for line in new.splitlines(keepends=True) if not line.startswith(top_level_settings)
            )
            if new != old:
                p.write_text(
                    "# Modified for package-relative imports and host-managed caches.\n" + new,
                    encoding="utf-8",
                )
        previous = Path.cwd()
        try:
            os.chdir(stage)
            return uv_build.build_wheel(str(out), config_settings)
        finally:
            os.chdir(previous)


if __name__ == "__main__":
    print(build_wheel(sys.argv[1] if len(sys.argv) > 1 else ROOT / "wheels"))
