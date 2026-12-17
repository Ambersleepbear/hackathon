"""
讀回 spinlog / drivelog 記錄的感測器讀值，畫成圖
  1. 車子跑完含 spinlog 或 drivelog 的路徑後，接上燒錄器：
     avrdude -c avrispv2 -P usb -p m328p -B 1MHz -U eeprom:r:spinlog.hex:i
  2. python read_spinlog.py spinlog.hex       → 產生 spinlog.png 和 spinlog.csv
drivelog 記的是原始讀值，這支程式會用 EEPROM 裡的校正值（0x10~0x1B）換算成 0~100，兩種都畫出來
"""
import sys
ADDR, N, DT = 0x40, 300, 10

def read_ihex(path):
    mem, base = {}, 0
    for line in open(path):
        line = line.strip()
        if not line.startswith(':'): continue
        b = bytes.fromhex(line[1:]); n, addr, typ = b[0], (b[1] << 8) | b[2], b[3]
        if typ == 0:
            for i in range(n): mem[base + addr + i] = b[4 + i]
        elif typ == 2: base = ((b[4] << 8) | b[5]) << 4
        elif typ == 4: base = ((b[4] << 8) | b[5]) << 16
    return mem

mem = read_ihex(sys.argv[1] if len(sys.argv) > 1 else 'spinlog.hex')
u16 = lambda a: mem.get(a, 0) | (mem.get(a + 1, 0) << 8)
mins = [u16(0x10 + 2 * i) for i in range(3)]
maxs = [u16(0x16 + 2 * i) for i in range(3)]
print('EEPROM 校正值  min:', mins, ' max:', maxs)
L = 0x300
nleg = mem.get(L + 2, 0)
if 0 < nleg <= 32:
    print('出發時電池：%d mV' % u16(L))
    print('每段黑直條時間（ms）：', [mem.get(L + 3 + i, 0) * 4 for i in range(nleg)])
    print('實際用來算停車的值：  ', [mem.get(L + 35 + i, 0) * 4 for i in range(nleg)])
tag = (mem.get(ADDR), mem.get(ADDR + 1))
if tag == (0xA5, 0x5A): kind = 'spinlog'
elif tag == (0xA6, 0x5B): kind = 'drivelog'
elif tag == (0xA7, 0x5C): kind = 'turnlog'
elif tag == (0xA8, 0x5D): kind = 'runlog'
else: sys.exit('EEPROM 裡沒有 spinlog / drivelog 記錄（車子有跑到那一步嗎？）')
n = mem.get(ADDR - 2, 0xff) | (mem.get(ADDR - 1, 0xff) << 8)
if 0 < n <= N:
    if n < N and tag not in ((0xA7, 0x5C), (0xA8, 0x5D)): print(f'注意：這次只記了 {n} 筆，後面的是舊資料，已經略過（中途按了按鈕？）')
    N = n
data = [[mem[ADDR + 2 + 3 * i + k] for k in range(3)] for i in range(N)]
el = mem.get(ADDR - 4, 0xff) | (mem.get(ADDR - 3, 0xff) << 8)
if 0 < el < 0xffff and N:
    DT = el / N
    print(f'實際經過 {el} ms，每筆約 {DT:.1f} ms')
phase = None
if kind == 'turnlog':
    phase = [r[2] & 3 for r in data]
    data = [[r[0], r[1], r[2] & 0xFC] for r in data]
if kind == 'runlog':
    phase = [r[2] & 7 for r in data]
    data = [[r[0], r[1], r[2] & 0xF8] for r in data]
if kind == 'drivelog':
    raw = [[v * 4 for v in r] for r in data]
    cal = [[max(0, min(100, (min(max(v, mins[k]), maxs[k]) - mins[k]) * 100 // (maxs[k] - mins[k] + 1))) for k, v in enumerate(r)] for r in raw]
else:
    raw, cal = None, data
with open('spinlog.csv', 'w') as f:
    f.write('ms,left,center,right' + (',raw_left,raw_center,raw_right' if raw else '') + (',code' if phase else '') + '\n')
    for i in range(N):
        f.write(','.join(map(str, [round(i * DT)] + cal[i] + (raw[i] if raw else []) + ([phase[i]] if phase else []))) + '\n')
print('類型：', kind, '，已存 spinlog.csv')
if raw:
    for k, name in enumerate(('左', '中', '右')):
        col = [r[k] for r in raw]
        print(f'  {name}：原始讀值最小 {min(col)}、最大 {max(col)}（校正範圍 {mins[k]}~{maxs[k]}）')
try:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    t = [i * DT for i in range(N)]
    rows = 2 if raw else 1
    fig, ax = plt.subplots(rows, 1, figsize=(12, 3.5 * rows), squeeze=False)
    for k, name in enumerate(('left', 'center', 'right')):
        ax[0][0].plot(t, [r[k] for r in cal], label=name, lw=2 if k == 1 else 1)
    ax[0][0].axhline(75, ls='--', c='gray'); ax[0][0].axhline(30, ls=':', c='gray')
    ax[0][0].set_ylabel('calibrated (0-100)'); ax[0][0].legend(); ax[0][0].set_title(kind)
    if raw:
        for k, name in enumerate(('left', 'center', 'right')):
            ax[1][0].plot(t, [r[k] for r in raw], label=name, lw=2 if k == 1 else 1)
            ax[1][0].axhline(mins[k], ls=':', c='C%d' % k); ax[1][0].axhline(maxs[k], ls='--', c='C%d' % k)
        ax[1][0].set_ylabel('raw ADC'); ax[1][0].legend()
    if phase:
        lab = ('code x12: 0 gap1 1 bar 2 gap2 3 cross 4 to-centre 5 turn-leave 6 turn-find' if kind == 'runlog' else 'phase x25')
        ax[0][0].step(t, [p * (12 if kind == 'runlog' else 25) for p in phase], where='post', c='k', lw=1, label=lab)
        ax[0][0].axhline(45, ls=':', c='purple'); ax[0][0].axhline(60, ls=':', c='teal'); ax[0][0].legend(fontsize=8)
    ax[-1][0].set_xlabel('ms'); plt.tight_layout(); plt.savefig('spinlog.png'); print('已存 spinlog.png')
except ImportError:
    print('沒有 matplotlib，只輸出 csv')
