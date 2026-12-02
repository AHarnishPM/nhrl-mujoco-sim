import numpy as np, cv2
from scipy import ndimage as ndi

CLASSES = ["floor", "white", "teal", "pink", "navy", "debris", "darkfloor"]
PROTO = {  # normalized LAB (OpenCV 8-bit scale); several prototypes per class allowed
    "floor": [(106, 128, 127), (118, 127, 129), (96, 128, 127)],
    "darkfloor": [(80, 128, 127), (65, 128, 126)],
    "white": [(189, 128, 132), (205, 128, 130), (170, 127, 131)],
    "teal": [(140, 115, 119), (155, 112, 118), (125, 117, 121)],
    "pink": [(114, 161, 130), (130, 165, 128), (100, 155, 130)],
    "navy": [(75, 134, 120), (49, 134, 120), (62, 136, 118)],
    "debris": [(151, 129, 136), (170, 130, 142), (135, 130, 138), (190, 129, 140)],
}

def normalize(img, unk, sigma=45, target=(100, 98, 98)):
    m = img.astype(np.float32)
    L = m.mean(2); mx, mn = m.max(2), m.min(2)
    cand = (~unk) & (mx - mn < 28) & (L > 60) & (L < 160)
    for it in range(3):
        w = cand.astype(np.float32)
        B = np.stack([cv2.GaussianBlur(m[..., c] * w, (0, 0), sigma) for c in range(3)], -1) / (cv2.GaussianBlur(w, (0, 0), sigma)[..., None] + 1e-6)
        rel = L / np.maximum(B.mean(2), 1)
        cand = (~unk) & (mx - mn < 28) & (rel > 0.85) & (rel < 1.15)
    ref = np.median(m[cand], 0)
    return np.clip(m / np.maximum(B, 1) * np.array(target, np.float32), 0, 255), ref

def classify(N, unk):
    lab = cv2.cvtColor(N.astype(np.uint8), cv2.COLOR_BGR2LAB).astype(np.float32)
    wts = np.array([1.0, 2.5, 2.5], np.float32)
    best = np.full(lab.shape[:2], 1e9, np.float32); lbl = np.zeros(lab.shape[:2], np.int8)
    for ci, name in enumerate(CLASSES):
        for p in PROTO[name]:
            d = (((lab - np.array(p, np.float32)) * wts) ** 2).sum(-1)
            better = d < best; best[better] = d[better]; lbl[better] = ci
    lbl[lbl == CLASSES.index("darkfloor")] = 0
    lbl[unk] = -1
    return lbl

def fill_from(lbl, mask_fill, src):
    out = lbl.copy(); take = mask_fill & (src >= 0); out[take] = src[take]; return out

def nearest_fill(lbl, bad):
    if not bad.any(): return lbl
    _, (iy, ix) = ndi.distance_transform_edt(bad, return_indices=True)
    return lbl[iy, ix]

def despeckle(lbl, ncls, min_area):
    """Mode filter + remove tiny islands (debris-sized blobs) by giving them their surroundings."""
    oh = np.stack([(lbl == c).astype(np.float32) for c in range(ncls)], -1)
    oh = np.stack([cv2.GaussianBlur(oh[..., c], (0, 0), 1.2) for c in range(ncls)], -1)
    lbl = oh.argmax(-1).astype(np.int8)
    for c in range(1, ncls):
        lab_, n = ndi.label(lbl == c)
        if n == 0: continue
        sizes = ndi.sum(np.ones_like(lbl), lab_, range(1, n + 1))
        small = np.isin(lab_, np.nonzero(sizes < min_area)[0] + 1)
        lbl[small] = -1
    return nearest_fill(lbl, lbl < 0)

def rot_swap(lbl):
    r = lbl[::-1, ::-1].copy()
    p, t = CLASSES.index("pink"), CLASSES.index("teal")
    r2 = r.copy(); r2[r == p] = t; r2[r == t] = p
    return r2
