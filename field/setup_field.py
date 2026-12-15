"""
步驟 1：架好相機、場地上「什麼都不要放」，跑這支一次
  python setup_field.py --cam 0        用攝影機（按空白鍵拍，q 離開）
  python setup_field.py 空場地.jpg     用照片
做的事：
  1. 有 calib/camera.npz 就先去鏡頭變形
  2. 找格線交叉點，算單應性 H（畫面像素 → 俯視圖）
  3. 存 field.npz：H、俯視圖大小、空場地的俯視圖（給瓶蓋偵測當背景）
相機之後不能再動；動了就重跑這支
"""
import cv2, numpy as np, sys, os, argparse
from detect_field import detect_field

S = 200      # 俯視圖裡 1 格 = 200 px
M = 60       # 俯視圖四周留白（px），格子外圍的瓶蓋也看得到
HERE = os.path.dirname(os.path.abspath(__file__))
CAM_FILE = os.path.join(HERE, 'calib', 'camera.npz')
FIELD_FILE = os.path.join(HERE, 'field.npz')

def open_camera(idx=0, w=1280, h=720):
    """開攝影機並設定解析度；校正和正式使用必須是同一個解析度"""
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW) if os.name == 'nt' else cv2.VideoCapture(idx)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    ok, im = cap.read()
    if not ok:
        raise SystemExit(f'打不開攝影機 {idx}，筆電內建鏡頭通常是 0，外接的試 1')
    print('攝影機解析度', im.shape[1], 'x', im.shape[0])
    return cap

def load_undistort():
    """回傳一個去變形的函式；沒有校正檔就原樣回傳"""
    if not os.path.exists(CAM_FILE):
        print('沒有 calib/camera.npz，不做去變形')
        return lambda im: im
    d = np.load(CAM_FILE)
    K, dist = d['K'], d['dist']
    print('載入鏡頭校正', CAM_FILE)
    maps = {}
    def und(im):
        h, w = im.shape[:2]
        if (w, h) not in maps:
            maps[(w, h)] = cv2.initUndistortRectifyMap(K, dist, None, K, (w, h), cv2.CV_16SC2)
        m1, m2 = maps[(w, h)]
        return cv2.remap(im, m1, m2, cv2.INTER_LINEAR)
    return und

def _fit(im, rows, cols):
    pts, _ = detect_field(im, rows, cols)
    if pts is None:
        return None
    dst = np.float32([[M + c * S, M + r * S] for r in range(rows) for c in range(cols)])
    H, _ = cv2.findHomography(np.float32(pts.reshape(-1, 2)), dst)
    err = np.linalg.norm(cv2.perspectiveTransform(np.float32(pts.reshape(-1, 1, 2)), H).reshape(-1, 2) - dst, axis=1)
    return pts, H, err.mean() / S          # 誤差換成「格」為單位

def setup(im, rows=6, cols=4):
    # 場地可能直放或橫放：兩種都試，留下格子對得最整齊（重投影誤差最小）的
    tries = [(r, c, _fit(im, r, c)) for r, c in ((rows, cols), (cols, rows))]
    tries = [t for t in tries if t[2] is not None]
    if not tries:
        return None
    rows, cols, (pts, H, e) = min(tries, key=lambda t: t[2][2])
    if e > 0.05:
        print(f'格子對不太上（誤差 {e:.3f} 格），檢查 setup_detected.jpg')
        return None
    print(f'找到 {rows} x {cols} 個交叉點，誤差 {e * 100:.1f}% 格')
    size = ((cols - 1) * S + 2 * M, (rows - 1) * S + 2 * M)
    ref = cv2.warpPerspective(im, H, size)
    return dict(H=H, size=np.array(size), S=S, M=M, rows=rows, cols=cols, ref=ref, pts=pts)

def save(f, im):
    np.savez(FIELD_FILE, **{k: v for k, v in f.items() if k != 'pts'})
    vis = im.copy()
    for x, y in f['pts'].reshape(-1, 2):
        cv2.circle(vis, (int(x), int(y)), 10, (0, 255, 0), -1)
    cv2.imwrite(os.path.join(HERE, 'setup_detected.jpg'), vis)
    cv2.imwrite(os.path.join(HERE, 'setup_topdown.jpg'), f['ref'])
    print('已存', FIELD_FILE, '（另有 setup_detected.jpg、setup_topdown.jpg 可檢查）')

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--cols', type=int, default=4)
    a = ap.parse_args()
    und = load_undistort()
    if a.image:
        im = und(cv2.imread(a.image))
        f = setup(im, a.rows, a.cols)
        if f is None: sys.exit('找不到格子，換個角度或光線再試')
        save(f, im)
    else:
        cap = open_camera(a.cam if a.cam is not None else 0)
        while True:
            ok, im = cap.read()
            if not ok: sys.exit('讀不到攝影機')
            im = und(im)
            cv2.imshow('setup (SPACE = detect, q = quit)', im)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'): break
            if k == ord(' '):
                f = setup(im, a.rows, a.cols)
                if f is None:
                    print('找不到格子，再試一次'); continue
                save(f, im)
                cv2.imshow('topdown', f['ref']); cv2.waitKey(0); break
