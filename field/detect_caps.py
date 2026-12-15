"""
步驟 2：瓶蓋偵測（先跑過 setup_field.py）
  python detect_caps.py --cam 0       即時
  python detect_caps.py 照片.jpg      單張，輸出 caps_result.jpg
做法：
  1. 去鏡頭變形 → 用 H 轉成俯視圖
  2. 跟「空場地」俯視圖相減，差很多的地方就是多出來的東西
     （變暗打五折、變亮加重、顏色差全算：影子只會變暗，白瓶蓋是變亮）
  3. 去雜點後找輪廓，留下大小像瓶蓋、形狀夠圓的
  4. 換成格子座標：(0,0) 是左上角交叉點，x 往右、y 往下，1 = 一格
注意：機器人也會被減出來；它們有 ArUco，之後用 marker 位置把那一區排除即可
"""
import cv2, numpy as np, sys, os, argparse
from setup_field import load_undistort, open_camera, FIELD_FILE

# 可調參數
DIFF_TH = 35            # 跟空場地差多少算「有東西」
BRIGHT_W = 1.5          # 比空場地「更亮」的加權；白瓶蓋抓不完整就調大
MIN_AREA = 0.01         # 瓶蓋面積下限（單位：一格面積）
MAX_AREA = 0.35         # 上限；比這大的多半是機器人
MIN_CIRC = 0.8          # 凸包的圓度 4πA/P²：正圓 1、正方形 0.79、2:1 長方形 0.70
MAX_ASPECT = 1.4        # 長寬比上限；黑線條是長方形會被擋掉
MIN_FILL = 0.6          # 輪廓面積 / 凸包面積；紙張移位造成的細長邊條會被擋掉

def load_field():
    d = np.load(FIELD_FILE)
    return {k: d[k] for k in d.files}

def diff_mask(top, ref):
    a = cv2.cvtColor(cv2.GaussianBlur(top, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.int16)
    b = cv2.cvtColor(cv2.GaussianBlur(ref, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.int16)
    # 影子只會讓畫面「變暗」，所以變暗打五折；變亮（白瓶蓋在灰紙上）全算
    d = a[..., 0] - b[..., 0]
    # 只在原本是白紙的地方加重；黑線變亮多半是曝光變化，不是瓶蓋
    on_paper = b[..., 0] > 128
    dL = np.where((d > 0) & on_paper, d * BRIGHT_W, np.abs(d) * 0.5)
    dC = np.sqrt(((a[..., 1:] - b[..., 1:]) ** 2).sum(-1))
    m = (np.maximum(dL, dC) > DIFF_TH).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return m

EXCLUDE_R = 0.45        # 機器人周圍多大範圍不找瓶蓋（格）；Pocketbot 約 5 cm 寬，量好格子大小再調

def detect_caps(im, f, und=lambda x: x, exclude=()):
    """exclude：機器人的 (gx, gy) 列表，那附近不找瓶蓋
    回傳 (瓶蓋列表, 俯視圖, 遮罩)。每個瓶蓋：gx, gy（格子座標）、node（最近交叉點）、cell（哪一格）、px（俯視圖像素）"""
    S, M = int(f['S']), int(f['M'])
    top = cv2.warpPerspective(und(im), f['H'], tuple(int(v) for v in f['size']))
    mask = diff_mask(top, f['ref'])
    for gx, gy in exclude:
        cv2.circle(mask, (int(M + gx * S), int(M + gy * S)), int(EXCLUDE_R * S), 0, -1)
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    caps = []
    for c in cs:
        h = cv2.convexHull(c)                 # 白邊沒抓全時輪廓會缺角，用凸包判斷形狀
        A = cv2.contourArea(h)
        if not (MIN_AREA * S * S < A < MAX_AREA * S * S):
            continue
        P = cv2.arcLength(h, True)
        if 4 * np.pi * A / (P * P + 1e-6) < MIN_CIRC:
            continue
        (_, _), (w, hh), _ = cv2.minAreaRect(h)
        if max(w, hh) / max(1, min(w, hh)) > MAX_ASPECT:
            continue
        if cv2.contourArea(c) / A < MIN_FILL:
            continue
        (x, y), r = cv2.minEnclosingCircle(h)
        gx, gy = (x - M) / S, (y - M) / S
        node = (int(np.floor(gx + 0.5)), int(np.floor(gy + 0.5)))   # 最近的交叉點
        cell = (int(np.floor(gx)), int(np.floor(gy)))               # 落在哪一格
        caps.append(dict(gx=round(gx, 2), gy=round(gy, 2), node=node, cell=cell, px=(int(x), int(y)), r=int(r)))
    caps.sort(key=lambda k: (k['gy'], k['gx']))
    return caps, top, mask

def draw(top, caps, f):
    vis = top.copy()
    for k in caps:
        cv2.circle(vis, k['px'], k['r'] + 4, (0, 0, 255), 3)
        cv2.putText(vis, '(%.2f,%.2f)' % (k['gx'], k['gy']), (k['px'][0] - 50, k['px'][1] - k['r'] - 10),
                    0, 0.6, (0, 0, 255), 2)
    return vis

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    a = ap.parse_args()
    f = load_field(); und = load_undistort()
    if a.image:
        caps, top, mask = detect_caps(cv2.imread(a.image), f, und)
        for k in caps: print(k)
        cv2.imwrite('caps_result.jpg', draw(top, caps, f))
        cv2.imwrite('caps_mask.jpg', mask)
        print('共', len(caps), '個瓶蓋，結果存在 caps_result.jpg')
    else:
        cap = open_camera(a.cam if a.cam is not None else 0)
        while True:
            ok, im = cap.read()
            if not ok: sys.exit('讀不到攝影機')
            caps, top, mask = detect_caps(im, f, und)
            cv2.imshow('caps (s = save frame, q = quit)', draw(top, caps, f))
            cv2.imshow('mask', mask)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'): break
            if k == ord('s'):                 # 存原始畫面，偵測有問題時拿來調參數
                n = len([x for x in os.listdir('.') if x.startswith('frame_')])
                cv2.imwrite(f'frame_{n:02d}.png', im); print('存了', f'frame_{n:02d}.png')
