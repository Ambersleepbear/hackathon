"""
整合：一次跑完鏡頭去變形 → 機器人追蹤 → 瓶蓋偵測（避開機器人）
  python vision.py --cam 0       即時；s = 存原始畫面，q = 離開
  python vision.py 照片.jpg      單張，輸出 vision_result.jpg
每一幀的結果整理成 state（dict），之後要傳給規劃組 / 德國組就從這裡送出去
"""
import cv2, numpy as np, sys, os, json, time, argparse
from setup_field import load_undistort, open_camera, FIELD_FILE
from robots import detect_robots, draw_robots, load_K
from detect_caps import detect_caps, draw

def step(im, f, und, K):
    im = und(im)
    rs = detect_robots(im, f, K)
    excl = [(r['gx'], r['gy']) for r in rs] + [r['raw'] for r in rs]   # 修正後與俯視圖上看到的位置都避開
    caps, top, mask = detect_caps(im, f, exclude=excl)
    state = dict(t=round(time.time(), 3),
                 robots=[dict(id=r['id'], name=r['name'], x=r['gx'], y=r['gy'], heading=r['heading']) for r in rs],
                 caps=[dict(x=c['gx'], y=c['gy'], node=c['node']) for c in caps])
    vis = draw_robots(draw(top, caps, f), rs, f)
    return state, vis, mask

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('image', nargs='?')
    ap.add_argument('--cam', type=int)
    a = ap.parse_args()
    f = dict(np.load(FIELD_FILE)); und = load_undistort(); K = load_K()
    if a.image:
        state, vis, _ = step(cv2.imread(a.image), f, und, K)
        print(json.dumps(state, ensure_ascii=False, indent=1))
        cv2.imwrite('vision_result.jpg', vis)
    else:
        cap = open_camera(a.cam if a.cam is not None else 0)
        last = 0
        while True:
            ok, im = cap.read()
            if not ok: sys.exit('讀不到攝影機')
            state, vis, mask = step(im, f, und, K)
            if time.time() - last > 1:                        # 每秒印一次
                print(json.dumps(state, ensure_ascii=False)); last = time.time()
            cv2.imshow('vision (s = save frame, q = quit)', vis)
            cv2.imshow('mask', mask)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'): break
            if k == ord('s'):
                n = len([x for x in os.listdir('.') if x.startswith('frame_')])
                cv2.imwrite(f'frame_{n:02d}.png', im); print('存了', f'frame_{n:02d}.png')
