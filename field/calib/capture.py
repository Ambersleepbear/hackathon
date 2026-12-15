"""
鏡頭校正 1/2：拍棋盤格照片
  1. 把 chessboard.png 用 A4 印出來（100% 原尺寸、不要縮放），貼在硬板上保持平整
  2. python capture.py --cam 0
  3. 拿著棋盤格在鏡頭前換位置、換角度（遠近、傾斜、移到畫面四個角落都要有）
     畫面上有彩色角點 = 偵測到，按空白鍵存一張；拍 15~25 張，q 離開
  解析度要跟之後正式使用時一樣，校正結果才對得上
"""
import cv2, os, sys, argparse
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from setup_field import open_camera
ap = argparse.ArgumentParser()
ap.add_argument('--cam', type=int, default=0)
ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'imgs'))
ap.add_argument('--board', default='9x6', help='內角點數 寬x高')
a = ap.parse_args()
bw, bh = map(int, a.board.split('x'))
os.makedirs(a.out, exist_ok=True)
n = len(os.listdir(a.out))
cap = open_camera(a.cam)
while True:
    ok, im = cap.read()
    if not ok: raise SystemExit('讀不到攝影機')
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(g, (bw, bh), cv2.CALIB_CB_FAST_CHECK)
    vis = im.copy()
    if found: cv2.drawChessboardCorners(vis, (bw, bh), corners, found)
    cv2.putText(vis, f'saved {n}  board {"FOUND" if found else "not found"}  (SPACE/s save, q quit)', (10, 30), 0, 0.8, (0, 0, 255), 2)
    cv2.imshow('capture', vis)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('q'): break
    if k in (ord(' '), ord('s')):
        if not found:
            print('沒偵測到棋盤（畫面上沒有彩色角點），這張不存')
            continue
        cv2.imwrite(os.path.join(a.out, f'{n:02d}.png'), im); n += 1
        print('存了', n, '張')
