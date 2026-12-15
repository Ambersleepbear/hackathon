"""
鏡頭校正 2/2：算相機內參與鏡頭變形
  python calibrate.py               （讀 imgs/ 裡的照片）
輸出 camera.npz（K 內參矩陣、dist 變形係數、影像大小），
setup_field.py 和 detect_caps.py 會自動讀它來去變形
看 RMS：< 0.5 px 很好，< 1 px 可以用，更大就重拍（照片模糊或棋盤不平）
"""
import cv2, numpy as np, glob, os, argparse
HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('--imgs', default=os.path.join(HERE, 'imgs'))
ap.add_argument('--board', default='9x6')
ap.add_argument('--square', type=float, default=25.0, help='格子邊長 mm（印出來量一下）')
a = ap.parse_args()
bw, bh = map(int, a.board.split('x'))
obj = np.zeros((bw * bh, 3), np.float32)
obj[:, :2] = np.mgrid[0:bw, 0:bh].T.reshape(-1, 2) * a.square      # 棋盤角點的真實座標（z = 0 平面）
objs, imgs, used, size = [], [], [], None
crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
for p in sorted(glob.glob(os.path.join(a.imgs, '*.*'))):
    g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
    if g is None: continue
    size = g.shape[::-1]
    found, c = cv2.findChessboardCorners(g, (bw, bh))
    if not found:
        print('找不到棋盤，略過', os.path.basename(p)); continue
    c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), crit)              # 角點精修到次像素
    objs.append(obj); imgs.append(c); used.append(p)
if len(used) < 8: raise SystemExit(f'只有 {len(used)} 張可用，至少要 8 張，建議 15 張以上')
rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, size, None, None)
print(f'用了 {len(used)} 張，RMS 重投影誤差 = {rms:.3f} px')
print('K =\n', np.round(K, 1)); print('dist =', np.round(dist.ravel(), 4))
# 每張的誤差，太大的那張可以刪掉重算
for p, o, c, r, t in zip(used, objs, imgs, rvecs, tvecs):
    e = np.linalg.norm(cv2.projectPoints(o, r, t, K, dist)[0].reshape(-1, 2) - c.reshape(-1, 2), axis=1).mean()
    print(f'  {os.path.basename(p)}: {e:.3f} px')
np.savez(os.path.join(HERE, 'camera.npz'), K=K, dist=dist, size=np.array(size))
im = cv2.imread(used[0])
cv2.imwrite(os.path.join(HERE, 'undistort_check.jpg'), np.hstack([im, cv2.undistort(im, K, dist)]))
print('已存 camera.npz；undistort_check.jpg 左邊原圖、右邊去變形（直線應該變直）')
