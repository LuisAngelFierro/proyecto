"""Run the cocotb tests locally (Windows friendly, no make needed).

Usage (with the OSS CAD Suite bin folder on PATH):
    python test/run_local.py            # RTL simulation
    python test/run_local.py vga        # only tests whose name contains "vga"

GitHub Actions keeps using test/Makefile; this script is only a local shortcut.
"""
import sys
from pathlib import Path

from cocotb_tools.runner import get_runner

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "src"


def main():
    runner = get_runner("icarus")
    build_dir = HERE / "sim_build" / "rtl"
    runner.build(
        sources=[SRC / "project.v", HERE / "tb.v"],
        hdl_toplevel="tb",
        includes=[SRC],
        build_dir=build_dir,
        always=True,
    )
    test_filter = sys.argv[1] if len(sys.argv) > 1 else None
    runner.test(
        test_module="test",
        hdl_toplevel="tb",
        test_dir=HERE,
        build_dir=build_dir,
        results_xml=str(HERE / "results.xml"),
        plusargs=["-fst"],
        test_filter=test_filter,
    )


if __name__ == "__main__":
    main()
