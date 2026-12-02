import numpy as np, json, sys
from scipy.optimize import least_squares
import cv2

def solve(top, left, right, bottom, pairs, init_quad):
    src = np.float32([[0,0],[1,0],[1,1],[0,1]]); dst = np.float32(init_quad)
    H0 = cv2.getPerspectiveTransform(src, dst); h0 = (H0 / H0[2,2]).ravel()[:8]
    def inv(h, p):
        H = np.append(h, 1).reshape(3,3); Hi = np.linalg.inv(H)
        q = Hi @ np.array([p[0], p[1], 1.0]); return q[:2] / q[2]
    def res(h):
        r = []
        for p in top: r.append(inv(h,p)[1])
        for p in left: r.append(inv(h,p)[0])
        for p in right: r.append(inv(h,p)[0]-1)
        for p in bottom: r.append(inv(h,p)[1]-1)
        for a,b in pairs:
            s = inv(h,a)+inv(h,b); r += [s[0]-1, s[1]-1]
        return np.array(r)
    sol = least_squares(res, h0)
    H = np.append(sol.x, 1).reshape(3,3)
    return H, res(sol.x)
