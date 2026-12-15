"""Exercise S0 left-opening filtering in the Keil ARM firmware."""

from test_cross_path import machine
from test_ring_integration import H, W, approach


def road(bounds):
    frame = bytearray(W * H)
    for row in range(H):
        left, right = bounds(row)
        frame[row * W + left + 1:row * W + right] = b"\xff" * (right - left - 1)
    return frame


def calibrated_run(left=35, right=153):
    run = machine(integrated=True)
    straight = road(lambda row: (left, right))
    for _ in range(4):
        run(straight)
        assert run.ring == 0
    return run


def check():
    opening = road(lambda row: (8 if 68 <= row <= 84 else 35, 153))
    run = calibrated_run()
    left, mid, right, valid, edges = run(opening)
    assert run.ring == 0 and run.state == 0
    assert run.base_mid[76] == 80
    for row in range(68, 85):
        assert (left[row], mid[row], right[row], valid[row], edges[row]) == (8, 94, 153, 1, 2)

    # No nominal width, too short, gradual widening, and ordinary bends.
    cases = (
        (machine(integrated=True), opening),
        (calibrated_run(), road(lambda row: (8 if 73 <= row <= 78 else 35, 153))),
        (calibrated_run(), road(lambda row: (35 - max(0, 27 - abs(76 - row)), 153))),
        (calibrated_run(), road(lambda row: (35 + (row - 90)**2 // 120,
                                            153 + (row - 90)**2 // 120))),
    )
    for run, frame in cases:
        _, mid, _, valid, _ = run(frame)
        assert run.ring == 0 and run.state == 0
        assert bytes(mid) == run.base_mid and bytes(valid) == run.base_valid

    # A false left edge must no longer hide an otherwise valid ring entrance.
    run = calibrated_run(32, 160)
    entry = approach()
    for row in range(H):
        entry[row * W:row * W + 9] = bytes(9)
    run(entry)
    assert run.ring == 1


if __name__ == "__main__":
    check()
    print("S0 left-opening tests passed")
