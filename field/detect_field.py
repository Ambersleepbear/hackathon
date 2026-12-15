"""
場地格子偵測：在照片或攝影機畫面裡找出格子場地的所有交叉點，算出單應性（像素 → 場地座標）
用法：python detect_field.py 照片.jpg
輸出：detected.jpg（標出直條和交叉點）、topdown.jpg（轉成正上方俯視圖，1 格 = 100 px）
預設場地是 3 × 5 格（6 條橫線、4 條直線），換場地就改 detect_field() 的 rows、cols
"""
import cv2, numpy as np, sys

def detect_field(im, rows=6, cols=4):
    """回傳 rows x cols 個交叉點的像素座標（由上到下、由左到右），失敗回傳 None"""
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    # 1. 找紙：亮的區域裡最大的那塊
    # 門檻跟著畫面亮度走（相機畫面通常比手機照片暗）
    paper = (g > 0.8 * np.percentile(g, 95)).astype(np.uint8) * 255
    paper = cv2.morphologyEx(paper, cv2.MORPH_CLOSE, np.ones((41, 41), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(paper)
    if n < 2:
        return None, None
    big = 1 + np.argmax(st[1:, cv2.CC_STAT_AREA])
    mask = (lab == big).astype(np.uint8) * 255
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hull = cv2.convexHull(max(cs, key=cv2.contourArea))
    mask = np.zeros_like(g); cv2.drawContours(mask, [hull], -1, 255, -1)
    # 2. 紙上的黑色區塊
    paper_level = np.median(g[(mask > 0) & (g > 0.8 * np.percentile(g, 95))])
    dark = ((g < 0.55 * paper_level) & (mask > 0)).astype(np.uint8) * 255
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cs, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hbars, vbars = [], []
    for c in cs:
        a = cv2.contourArea(c)
        if a < 300:
            continue
        (cx, cy), (w, h), ang = cv2.minAreaRect(c)
        fill = a / (w * h + 1e-6)
        if fill < 0.9 or max(w, h) / max(1, min(w, h)) < 1.6:
            continue                          # 不是直條（是 L、T、十字交叉塊）
        box = cv2.boxPoints(((cx, cy), (w, h), ang))
        # 沿長軸的兩端點
        e = sorted([(np.linalg.norm(box[i] - box[(i + 1) % 4]), i) for i in range(4)])
        i0 = e[0][1]; i1 = e[1][1]            # 兩條短邊
        p1 = (box[i0] + box[(i0 + 1) % 4]) / 2
        p2 = (box[i1] + box[(i1 + 1) % 4]) / 2
        d = p2 - p1
        (hbars if abs(d[0]) > abs(d[1]) else vbars).append((np.array([cx, cy]), p1, p2, a, np.linalg.norm(d)))
    allbars = hbars + vbars
    if not allbars:
        return None, (hbars, vbars)
    ma = np.median([b[3] for b in allbars]); ml = np.median([b[4] for b in allbars])
    ok = lambda b: 0.6 * ma < b[3] < 1.6 * ma and 0.7 * ml < b[4] < 1.4 * ml   # 大小要跟大多數直條差不多
    hbars = [b for b in hbars if ok(b)]; vbars = [b for b in vbars if ok(b)]
    # 允許少幾條（被擋住、跟交叉塊黏在一起），每排至少要剩一條
    if len(hbars) < 0.7 * rows * (cols - 1) or len(vbars) < 0.7 * cols * (rows - 1):
        return None, (hbars, vbars)

    def cluster(bars, k, axis):
        # 沿著直條的「垂直方向」投影後排序，在最大的 k-1 個間隔切開
        d = np.mean([(b[2] - b[1]) * (1 if (b[2] - b[1])[1 - axis] >= 0 else -1) for b in bars], axis=0)
        d = d / np.linalg.norm(d); n = np.array([-d[1], d[0]])
        if n[axis] < 0: n = -n
        proj = np.array([b[0] @ n for b in bars]); idx = np.argsort(proj)
        gaps = np.diff(proj[idx]); cut = np.sort(np.argsort(gaps)[-(k - 1):])
        groups, start = [], 0
        for c in list(cut) + [len(idx) - 1]:
            groups.append([bars[j] for j in idx[start:c + 1]]); start = c + 1
        return groups

    def fit(group):
        pts = np.float32([p for b in group for p in (b[1], b[2], b[0])])
        vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        return np.array([x0, y0]), np.array([vx, vy])

    hl = [fit(gp) for gp in cluster(hbars, rows, 1)]   # 每一橫排一條線
    vl = [fit(gp) for gp in cluster(vbars, cols, 0)]   # 每一直行一條線
    pts = np.zeros((rows, cols, 2))
    for r, (p, d) in enumerate(hl):
        for c, (q, e) in enumerate(vl):
            A = np.array([d, -e]).T
            t = np.linalg.solve(A, q - p)
            pts[r, c] = p + t[0] * d
    return pts, (hbars, vbars)

if __name__ == '__main__':
    im = cv2.imread(sys.argv[1])
    pts, (hb, vb) = detect_field(im)
    print('橫條', len(hb), '直條', len(vb))
    vis = im.copy()
    for b in hb: cv2.line(vis, tuple(map(int, b[1])), tuple(map(int, b[2])), (0, 0, 255), 6)
    for b in vb: cv2.line(vis, tuple(map(int, b[1])), tuple(map(int, b[2])), (255, 0, 0), 6)
    if pts is not None:
        R, C = pts.shape[:2]
        for r in range(R):
            for c in range(C):
                x, y = pts[r, c]
                cv2.circle(vis, (int(x), int(y)), 14, (0, 255, 0), -1)
                cv2.putText(vis, f'{c},{r}', (int(x) + 15, int(y) - 10), 0, 1.2, (0, 160, 0), 3)
        # 單應性：交叉點 → 場地座標（1 格 = 100 px）
        S = 100
        dst = np.float32([[c * S, r * S] for r in range(R) for c in range(C)])
        H, _ = cv2.findHomography(np.float32(pts.reshape(-1, 2)), dst)
        err = np.linalg.norm(cv2.perspectiveTransform(np.float32(pts.reshape(-1, 1, 2)), H).reshape(-1, 2) - dst, axis=1)
        print('單應性重投影誤差（px，1 格=100）：平均 %.2f 最大 %.2f' % (err.mean(), err.max()))
        M = 40
        T = np.array([[1, 0, M], [0, 1, M], [0, 0, 1]])
        top = cv2.warpPerspective(im, T @ H, ((C - 1) * S + 2 * M, (R - 1) * S + 2 * M))
        cv2.imwrite('topdown.jpg', top)
    cv2.imwrite('detected.jpg', cv2.resize(vis, None, fx=0.5, fy=0.5))
