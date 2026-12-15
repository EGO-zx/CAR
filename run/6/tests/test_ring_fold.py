from test_cross_ring_priority import mirror
from test_cross_path import machine, scene
from test_ring_integration import approach, W

def shape(tip=60, lower=92, kind="sharp"):
    f = approach(30, 62, lower)
    for y in range(120):
        d = abs(y-tip)
        if kind == "smooth":
            d = d*d//40
        if kind == "straight":
            d = y-tip
        x = min(180, 110+d)
        f[y*W+80:(y+1)*W] = bytes([255])*(x-80)+bytes(W-x)
    return f

def check():
    for flip in (lambda f: f, mirror):
        for tip in (58, 60, 62):
            f = flip(shape(tip))
            for already_entered in (False, True):
                run = machine(integrated=True)
                if already_entered:
                    run(flip(approach()))
                    assert run.ring == 1
                _, mid, _, valid, _ = run(f)
                assert run.ring == run.state == 0, (tip, already_entered)
                assert bytes(mid) == run.base_mid and bytes(valid) == run.base_valid
                assert not any(run.draw[2])
                run(flip(approach()))
                assert run.ring == 0
                run(flip(scene()))
                assert run.ring == 0 and run.state == 1 and run.mask == 15

        for f in (shape(kind="smooth"), shape(kind="straight"), approach()):
            run = machine(integrated=True)
            run(flip(approach()))
            run(flip(f))
            assert run.ring == 1

        # Sharp outer corner alone, with the other side closed.
        f = shape()
        for y in range(120):
            f[y*W:y*W+80] = bytes(36)+bytes([255])*44
        run = machine(integrated=True)
        run(flip(approach()))
        run(flip(f))
        assert run.ring == 1

        run = machine(integrated=True)
        for f in [approach(), approach(34,109,None)] + [approach(42,None,None,True)]*2:
            run(flip(f))
        assert run.ring == 2
        run(flip(shape()))
        assert run.ring == 2


if __name__ == "__main__":
    check()
    print("PASS: mirrored fold veto, S1 recovery, normal curves, closed side, S2 lock")
