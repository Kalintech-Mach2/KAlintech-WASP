"""Optimal assignment (Hungarian / Kuhn-Munkres), O(n^3), numpy only.

Given a cost matrix, pick at most one column per row and one row per column so the total
cost is as small as possible. Greedy "cheapest pair first" can be fooled when two targets
pass close together; this can't.
"""
import numpy as np

BIG = 1e9


def hungarian(cost):
    """cost: (n_rows, n_cols) array, BIG = not allowed. Returns list of (row, col) pairs."""
    cost = np.asarray(cost, float)
    n_r, n_c = cost.shape
    if n_r == 0 or n_c == 0:
        return []
    transposed = n_r > n_c
    if transposed:
        cost = cost.T
        n_r, n_c = n_c, n_r
    # potentials method (rows <= cols), 1-indexed
    u = np.zeros(n_r + 1)
    v = np.zeros(n_c + 1)
    p = np.zeros(n_c + 1, dtype=int)      # p[j] = row matched to column j
    way = np.zeros(n_c + 1, dtype=int)
    for i in range(1, n_r + 1):
        p[0] = i
        j0 = 0
        minv = np.full(n_c + 1, np.inf)
        used = np.zeros(n_c + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta, j1 = np.inf, 0
            for j in range(1, n_c + 1):
                if not used[j]:
                    cur = cost[i0 - 1, j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(n_c + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    pairs = []
    for j in range(1, n_c + 1):
        if p[j] and cost[p[j] - 1, j - 1] < BIG / 2:
            pairs.append((p[j] - 1, j - 1))
    if transposed:
        pairs = [(c, r) for r, c in pairs]
    return pairs


def assign_with_misses(cost, miss_cost):
    """Tracking assignment: each row (track) may take one column (detection) OR stay
    unassigned for miss_cost. Minimises total cost. Without the 'unassigned' option,
    plain Hungarian maximises the number of matches first, and a junk track can force
    good tracks onto the wrong detections."""
    cost = np.asarray(cost, float)
    n, m = cost.shape
    if n == 0 or m == 0:
        return []
    dummy = np.full((n, n), BIG)
    np.fill_diagonal(dummy, miss_cost)
    pairs = hungarian(np.hstack([cost, dummy]))
    return [(r, c) for r, c in pairs if c < m and cost[r, c] < BIG / 2]
