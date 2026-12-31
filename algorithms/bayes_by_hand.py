"""The numbers of the film about the Bayes filter: a corridor with ten places and three doors, a sensor that says "door" or "no door", and a robot that drives two places at a time. Run it with python algorithms/bayes_by_hand.py"""
import numpy as np
N, DOORS = 10, (1, 3, 7)
IS = np.array([i in DOORS for i in range(N)])
def likelihood(door, hit=.8, false=.1): p = np.where(IS, hit, false); return p if door else 1 - p      # p(z | x) for all places x
def transition(u=2, exact=.8, off=.1):
    """T[new, old]: one place too few, exact, one too many. At the end of the corridor the robot stops."""
    T = np.zeros((N, N))
    for x in range(N):
        for d, p in ((u - 1, off), (u, exact), (u + 1, off)): T[min(N - 1, x + d), x] += p
    return T
def update(bel, z, **k): b = likelihood(z, **k) * bel; return b / b.sum(), b.sum()
def predict(bel, u=2): return transition(u) @ bel

if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True, linewidth=150)
    def run(seq, **k):
        b = np.full(N, 1 / N); print("start      ", b)
        for s in seq:
            if s in ("door", "wall"): b, e = update(b, s == "door", **k); print(f"{s:8} {e:.4f}", b, "best", b.argmax())
            else: b = predict(b); print("drive 2        ", b)
    print("the film"); run(["door", 2, "door", 2, "wall", 2, "door"])
    print("one wrong measurement at place 5"); run(["door", 2, "door", 2, "door", 2, "door"])
    print("the same with a sensor model without errors"); run(["door", 2, "door", 2], hit=1., false=0.)
    # a check without the equations: many robots that really drive and measure; only those with the same measurements count
    r = np.random.default_rng(1); n = 4_000_000; x = r.integers(0, N, n); keep = np.ones(n, bool)
    for s in ["door", 2, "door", 2, "wall", 2, "door"]:
        if s == 2: x = np.minimum(N - 1, x + r.choice([1, 2, 3], n, p=[.1, .8, .1]))
        else: keep &= (r.random(n) < np.where(IS[x], .8, .1)) == (s == "door")
    print("counted with", keep.sum(), "of", n, "robots", np.bincount(x[keep], minlength=N) / keep.sum())
