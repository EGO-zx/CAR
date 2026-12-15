"""Replay staggered side openings against the linked firmware."""
from test_cross_ring_priority import mirror
from test_cross_path import machine, scene
from test_ring_integration import approach, W


def staggered(start=42, stop=52, end=W):
    f = approach(52, 68)
    for y in range(start, stop):
        f[y*W+160:y*W+end] = bytes([255])*(end-160)
    return f


def tilted():
    f = approach(52, 68)
    for y in range(41, 53):
        n = min(25, (53-y)*2)
        f[y*W+160:y*W+160+n] = bytes([255])*n
    return f

def noisy():
    f = staggered()
    f[48*W+166] = 0
    return f

def clipped():
    f = approach(52,68)
    for y in range(120):
        f[y*W+160:y*W+181] = bytes([255])*21
    for y in range(42,52):
        f[y*W+181:(y+1)*W] = bytes([255])*7
    return f

def check():
    for flip in (lambda f: f, mirror):
        for frame in (tilted(), noisy(), clipped(), staggered(), staggered(32, 42), staggered(end=179), staggered(48, 58)):
            run = machine(integrated=True)
            for _ in range(3):
                _, mid, _, valid, _ = run(flip(frame))
                assert run.state == run.ring == 0 and run.mask != 15
                assert bytes(mid) == run.base_mid and bytes(valid) == run.base_valid
            run(flip(scene(40, 75, .18)))
            assert run.state == 1 and run.ring == 0
        run = machine(integrated=True)
        run(flip(staggered()))
        # Hold exactly one frame after the last paired opening.
        run(flip(approach(52, 68)))
        assert run.ring == run.state == 0
        run(flip(approach(52, 68)))
        assert run.ring == 1
        # Identical partial and complete cross after different approach histories.
        for history in ([], [tilted()], [staggered(), approach(52, 68)]):
            run = machine(integrated=True)
            for prev in history:
                run(flip(prev))
            run(flip(scene(40, 70, missing="lower_left")))
            assert run.ring == 0 and run.mask in (7, 11)
            run(flip(scene(40, 70)))
            assert run.ring == 0 and run.state == 1 and run.mask == 15
        for frame in (approach(52, 68), staggered(44, 46), staggered(28, 36)):
            run = machine(integrated=True)
            run(flip(frame))
            assert run.ring == 1 and run.state == 0
            run(flip(staggered()))
            assert run.ring == 1


if __name__ == "__main__":
    check()
    print("PASS: staggered openings, ordinary guidance, cross handoff, isolated openings and locks")
