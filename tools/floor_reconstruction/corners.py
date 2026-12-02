import numpy as np
def fill_triangle(lbl, cls, corner, rows, side):
    """Fit the hypotenuse of a corner triangle of class `cls` and fill everything on the corner side.
    corner 'tl': for rows in `rows`, edge = max x of cls; 'br': edge = min x."""
    ys, xs = [], []
    for y in rows:
        idx = np.nonzero(lbl[y] == cls)[0]
        if len(idx) < 5: continue
        xs.append(idx.max() if corner == 'tl' else idx.min()); ys.append(y)
    a, b = np.polyfit(ys, xs, 1)
    Y, X = np.mgrid[0:lbl.shape[0], 0:lbl.shape[1]]
    edge = a * Y + b
    m = (X < edge) if corner == 'tl' else (X > edge)
    keep = (lbl == 1) & m          # white text sitting on the triangle stays
    lbl[m & ~keep] = cls
    return a, b
