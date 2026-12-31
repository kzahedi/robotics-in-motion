"""Inverse kinematics with numbers that one can follow by hand: closed form with two elbows, Jacobian, Newton steps, singularity, damped least squares, cyclic coordinate descent, and the null space of an arm with one joint more than needed. Needs only numpy."""
import numpy as np
np.set_printoptions(precision=4, suppress=True); deg = np.degrees; rad = np.radians
def fk(q, L): a = np.cumsum(q); return np.array([L @ np.cos(a), L @ np.sin(a)])
def jac(q, L): a = np.cumsum(q); x, y = L * np.cos(a), L * np.sin(a); return np.array([[-y[i:].sum() for i in range(len(L))], [x[i:].sum() for i in range(len(L))]])
def closed(p, L):
    r2 = p @ p; c = (r2 - L[0] ** 2 - L[1] ** 2) / (2 * L[0] * L[1]); out = []
    for s in (1, -1): q2 = s * np.arccos(c); out.append((np.arctan2(p[1], p[0]) - np.arctan2(L[1] * np.sin(q2), L[0] + L[1] * np.cos(q2)), q2))
    return r2, c, out
if __name__ == "__main__":
    L = np.array([300., 250.]); p = np.array([350., 300.]); r2, c, two = closed(p, L); print("closed form: r2", r2, "cos q2", c); [print("  ", deg(q), fk(np.array(q), L)) for q in two]
    print("beta", deg(np.arctan2(300, 350)), "alpha", deg(np.arctan2(250 * np.sin(two[0][1]), 300 + 250 * np.cos(two[0][1]))))
    q = rad([20., 60.])
    for k in range(5): e = p - fk(q, L); J = jac(q, L); d = np.linalg.solve(J, e); print(f"Newton {k}: q", deg(q), "hand", fk(q, L), "e", e, "|e|", np.hypot(*e), "\nJ", J.tolist(), "det", np.linalg.det(J), "inv", np.linalg.inv(J).tolist(), "dq", d, deg(d)); q = q + d
    print("numeric J", np.array([(fk(rad([20, 60]) + h, L) - fk(rad([20, 60]) - h, L)) / 2e-6 for h in np.eye(2) * 1e-6]).T)
    for q2 in (60, 10, 2): J = jac(rad([30, q2]), L); e = -10 * np.array([np.cos(rad(30 + q2 / 2)), np.sin(rad(30 + q2 / 2))]); print("near singular", q2, "det", np.linalg.det(J), "dq for 10 mm inwards", deg(np.linalg.solve(J, e)), [(lam, deg(J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(2), e))) for lam in (20, 50, 100)])
    L3 = np.array([300., 250., 150.]); p = np.array([350., 300.]); q = rad([30., 40., -20.])
    for k in range(40):
        if k in (0, 1, 2, 5, 10, 20): print("CCD round", k, deg(q), fk(q, L3), np.hypot(*(p - fk(q, L3))))
        for i in (2, 1, 0):
            o = fk(q[:i], L3[:i]) if i else np.zeros(2); h, g = fk(q, L3) - o, p - o; d = (np.arctan2(g[1], g[0]) - np.arctan2(h[1], h[0]) + np.pi) % (2 * np.pi) - np.pi
            if k == 0: print("  joint", i + 1, "hand dir", deg(np.arctan2(h[1], h[0])), "target dir", deg(np.arctan2(g[1], g[0])), "turn", deg(d))
            q[i] += d
            if k == 0: print("   ->", fk(q, L3), np.hypot(*(p - fk(q, L3))))
    q = rad([30., 40., -20.]); J = jac(q, L3); n = np.cross(J[0], J[1]); n /= np.abs(n).max(); print("null space", J, n, J @ n)