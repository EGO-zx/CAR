"""Replay overlapping cross/ring cues through the linked ARM firmware."""
from test_cross_path import machine, scene
from test_ring_integration import approach, W


def mirror(frame):
    return b"".join(frame[i:i+W][::-1] for i in range(0, len(frame), W))


def check():
    entry = approach(30, 68)
    both = entry.copy()
    both[:58*W] = scene(10, 46)[:58*W]
    for flip in (lambda frame: frame, mirror):
        run = machine(integrated=True)
        run(flip(both))
        assert run.mask == 15 and run.state == 1 and run.ring == 0
        run(flip(entry))
        assert run.state != 0 and run.ring == 0
        run = machine(integrated=True)
        run(flip(entry))
        assert run.state == 0 and run.ring == 1
        run(flip(both))
        assert run.state == 0 and run.ring == 1


if __name__ == "__main__":
    check()
    print("PASS: mirrored same-frame priority and active path locks")
