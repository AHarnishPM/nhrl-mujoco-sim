import numpy as np, cv2
# final palette (RGB): lighting-corrected, not washed out
COLORS = {0: (106, 109, 116), 1: (236, 236, 230), 2: (58, 188, 204), 3: (232, 70, 148), 4: (70, 46, 116)}

def render(lbl, out_px, seams=(), seam_axis_v=(), seed=3, floor_noise=1.2, blur=1.3):
    n = lbl.shape[0]
    oh = np.stack([(lbl == c).astype(np.float32) for c in COLORS], -1)
    oh = np.stack([cv2.GaussianBlur(oh[..., i], (0, 0), blur) for i in range(oh.shape[-1])], -1)
    up = cv2.resize(oh, (out_px, out_px), interpolation=cv2.INTER_CUBIC).clip(0, None)
    up = up ** 6; up /= up.sum(-1, keepdims=True) + 1e-9          # sharpen, keep ~1 px antialiasing
    col = np.zeros((out_px, out_px, 3), np.float32)
    for i, c in enumerate(COLORS):
        col += up[..., i:i + 1] * np.array(COLORS[c], np.float32)
    rng = np.random.default_rng(seed)
    small = rng.standard_normal((out_px // 32, out_px // 32)).astype(np.float32)
    mott = cv2.resize(small, (out_px, out_px), interpolation=cv2.INTER_CUBIC) * 0.8
    col += (mott + rng.normal(0, floor_noise, (out_px, out_px)).astype(np.float32))[..., None]
    w = max(1, out_px // 900)
    for f in seams:            # vertical seams at fraction f of width
        x = int(f * out_px); col[:, x - w:x + w] *= 0.9
    for f in seam_axis_v:      # horizontal seams
        y = int(f * out_px); col[y - w:y + w, :] *= 0.9
    return np.clip(col, 0, 255).astype(np.uint8)
