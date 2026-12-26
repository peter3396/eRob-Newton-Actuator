"""Offline six-axis reversal test with large wrist motion. Run python check_wrist.py."""

import numpy as np
import warp as wp

from run_arm import ROOT, load_arm, simulate
from score_arm import compare_reference


def check():
    wp.set_device("cpu")
    model = load_arm()
    from zeroerr_erob_oem.coupled import csp_inputs

    # Start at the first command of the Mecha case. Generate all later points analytically.
    with np.load(ROOT / "examples/pattern_1/command.npz") as first:
        origin = first["counts_local"][0]
    amplitude_deg = np.array([4, -5, 6, -8, 10, -12])
    cycles = np.array([1, 1, 2, 1, 2, 2])
    t = np.arange(1921)[:, None] / 800.0
    excursion = amplitude_deg * np.sin(2 * np.pi * cycles * t / 2.4) ** 3
    counts = origin + np.rint(excursion * (524288 / 360)).astype(np.int32)
    data = simulate(model, *csp_inputs(counts))
    travel = np.rad2deg(np.ptp(data["q"], axis=0))
    print("Output peak-to-peak by axis [deg]", np.round(travel, 4), flush=True)
    if np.any(travel < 0.90 * 2 * np.abs(amplitude_deg)):
        raise AssertionError("An output did not complete the expected excursion")
    compare_reference(counts, data)
    print("PASS  six moving axes including wrist reversal")


if __name__ == "__main__":
    check()
