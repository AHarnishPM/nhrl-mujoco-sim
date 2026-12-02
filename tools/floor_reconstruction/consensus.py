import numpy as np
import numpy.fft as F

def xcorr_shift(a, b, maxs):
    """shift (dy, dx) to apply to b (np.roll) to best match a."""
    A = F.rfft2(a.astype(float)); B = F.rfft2(b.astype(float))
    cc = F.irfft2(A * np.conj(B), s=a.shape)
    best = (-1e18, 0, 0)
    for dy in range(-maxs, maxs + 1):
        for dx in range(-maxs, maxs + 1):
            v = cc[dy % a.shape[0], dx % a.shape[1]]
            if v > best[0]: best = (v, dy, dx)
    return best[1], best[2]

def roll(a, dy, dx, fill=0):
    out = np.full_like(a, fill)
    H, W = a.shape[:2]
    ys, yd = (slice(0, H - dy), slice(dy, H)) if dy >= 0 else (slice(-dy, H), slice(0, H + dy))
    xs, xd = (slice(0, W - dx), slice(dx, W)) if dx >= 0 else (slice(-dx, W), slice(0, W + dx))
    out[yd, xd] = a[ys, xs]
    return out
