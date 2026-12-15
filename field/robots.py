"""
機器人追蹤：偵測機器人身上的 AprilTag（tag36h11），算出位置和朝向（格子座標）
  python robots.py --cam 0      即時
  python robots.py 照片.jpg     單張
貼法（教授的 marker 說明）：tag 貼在兩輪軸中點正上方、跟地面平行，tag 的上緣朝車頭
座標：跟瓶蓋一樣，(0,0) 是左上角交叉點，x 往右、y 往下，1 = 一格
朝向 heading：度，0 = 朝右（+x），90 = 朝畫面上方（-y），逆時針為正

視差修正：tag 在機器人頂上有高度，斜著看會偏。填好 CELL_MM（一格幾 mm）和
ROBOTS 裡每台的高度後，程式會用鏡頭內參 + 單應性算出相機位置，把高度造成的偏移扣掉
"""
import cv2, numpy as np, sys, os, argparse
from setup_field import load_undistort, open_camera, FIELD_FILE, CAM_FILE

# ===== 量好之後填這裡 =====
CELL_MM = None                  # 一格（交叉點到交叉點）幾 mm；None = 不做視差修正
ROBOTS = {                      # tag ID: (名字, tag 離地高度 mm)
    42: ('pocketbot1', 0.0),
    43: ('pocketbot2', 0.0),     # 第二台要印不同 ID 的 tag
}
TAG_DICT = cv2.aruco.DICT_APRILTAG_36h11

_det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(TAG_DICT), cv2.aruco.DetectorParameters())

def camera_pose(f, K):
    """從 H 和 K 算相機姿態。回傳 (R, t)：地面點 (gx, gy, z) → 相機座標，單位是「格」
    地面座標的 z 軸指向地板裡面，所以離地高度 h 格 = z = -h"""
    S, M = float(f['S']), float(f['M'])
    A = np.array([[S, 0, M], [0, S, M], [0, 0, 1]])           # 格子座標 → 俯視圖像素
    G = np.linalg.inv(K) @ np.linalg.inv(f['H']) @ A           # 格子座標 → 相機（差一個比例）
    lam = 2 / (np.linalg.norm(G[:, 0]) + np.linalg.norm(G[:, 1]))
    if G[2, 2] < 0: lam = -lam                                 # 場地要在相機前方
    r1, r2, t = G[:, 0] * lam, G[:, 1] * lam, G[:, 2] * lam
    R = np.column_stack([r1, r2, np.cross(r1, r2)])
    U, _, Vt = np.linalg.svd(R); R = U @ Vt                    # 修成正交矩陣
    return R, t

def pix_to_grid(pts, f, K=None, pose=None, h_cells=0.0):
    """影像像素（已去變形）→ 格子座標。h_cells > 0 時，假設這些點在離地 h_cells 格的高度"""
    pts = np.float64(pts).reshape(-1, 2)
    S, M = float(f['S']), float(f['M'])
    if h_cells == 0 or pose is None:
        top = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), f['H']).reshape(-1, 2)
        return (top - M) / S
    R, t = pose
    C = -R.T @ t                                                # 相機中心（格子座標）
    rays = (R.T @ (np.linalg.inv(K) @ np.c_[pts, np.ones(len(pts))].T)).T
    s = (-h_cells - C[2]) / rays[:, 2]                          # 射線打到 z = -h 的平面
    return (C + rays * s[:, None])[:, :2]

def load_K():
    return np.load(CAM_FILE)['K'] if os.path.exists(CAM_FILE) else None

def detect_robots(im_und, f, K=None):
    """im_und：已去變形的畫面。回傳每台機器人 dict(id, name, gx, gy, heading, corners)"""
    g = cv2.cvtColor(im_und, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = _det.detectMarkers(g)
    out = []
    if ids is None:
        return out
    pose = camera_pose(f, K) if (K is not None and CELL_MM) else None
    for c, i in zip(corners, ids.ravel()):
        name, h_mm = ROBOTS.get(int(i), ('unknown', 0.0))
        h = h_mm / CELL_MM if (pose is not None and CELL_MM) else 0.0
        q = pix_to_grid(c.reshape(4, 2), f, K, pose, h)        # 4 個角：左上、右上、右下、左下（tag 正向）
        ctr = q.mean(0)
        nose = (q[0] + q[1]) / 2 - ctr                          # 往上緣 = 車頭
        heading = np.degrees(np.arctan2(-nose[1], nose[0]))
        raw = pix_to_grid(c.reshape(4, 2), f).mean(0)          # 沒修視差的位置：俯視圖上車身看起來在這附近
        out.append(dict(id=int(i), name=name, gx=round(float(ctr[0]), 3), gy=round(float(ctr[1]), 3),
                        heading=round(float(heading), 1), corners=q, raw=(float(raw[0]), float(raw[1]))))
    return out

def draw_robots(top, robots, f):
    S, M = float(f['S']), float(f['M'])
    tp = lambda p: (int(M + p[0] * S), int(M + p[1] * S))
    for r in robots:
        poly = np.array([tp(p) for p in r['corners']], np.int32)
        cv2.polylines(top, [poly], True, (255, 0, 0), 3)
        c = (r['gx'], r['gy']); a = np.radians(r['heading'])
        tip = (c[0] + 0.4 * np.cos(a), c[1] - 0.4 * np.sin(a))
        cv2.arrowedLine(top, tp(c), tp(tip), (255, 0, 0), 4, tipLength=0.3)
        cv2.putText(top, '%s %d (%.2f,%.2f) %.0fdeg' % (r['name'], r['id'], r['gx'], r['gy'], r['heading']),
                    (tp(c)[0] - 80, tp(c)[1] + 50), 0, 0.6, (255, 0, 0), 2)
    return top

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    ap.add_argument('--raw', action='store_true', help='輸入已經去變形過了，不要再做一次')
    a = ap.parse_args()
    f = dict(np.load(FIELD_FILE)); und = (lambda x: x) if a.raw else load_undistort(); K = load_K()
    size = tuple(int(v) for v in f['size'])
    def run(im):
        im = und(im)
        rs = detect_robots(im, f, K)
        return rs, draw_robots(cv2.warpPerspective(im, f['H'], size), rs, f)
    if a.image:
        rs, vis = run(cv2.imread(a.image))
        for r in rs: print({k: v for k, v in r.items() if k not in ('corners', 'raw')})
        cv2.imwrite('robots_result.jpg', vis); print('共', len(rs), '台，結果存在 robots_result.jpg')
    else:
        cap = open_camera(a.cam if a.cam is not None else 0)
        while True:
            ok, im = cap.read()
            if not ok: sys.exit('讀不到攝影機')
            rs, vis = run(im)
            cv2.imshow('robots (q = quit)', vis)
            if cv2.waitKey(1) & 0xFF == ord('q'): break
