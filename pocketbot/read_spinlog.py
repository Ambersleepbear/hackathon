"""
讀回 spinlog 記錄的感測器讀值，畫成圖
  1. 車子跑完含 spinlog 的路徑後，接上燒錄器：
     avrdude -c avrispv2 -P usb -p m328p -B 1MHz -U eeprom:r:spinlog.hex:i
  2. python read_spinlog.py spinlog.hex       → 產生 spinlog.png 和 spinlog.csv
"""
import sys
ADDR, N, DT = 0x40, 300, 10

def read_ihex(path):
    mem = {}
    base = 0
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
if mem.get(ADDR) != 0xA5 or mem.get(ADDR + 1) != 0x5A:
    sys.exit('EEPROM 裡沒有 spinlog 記錄（車子有跑到 spinlog 那一步嗎？）')
rows = [(i * DT, mem[ADDR + 2 + 3 * i], mem[ADDR + 3 + 3 * i], mem[ADDR + 4 + 3 * i]) for i in range(N)]
with open('spinlog.csv', 'w') as f:
    f.write('ms,left,center,right\n')
    for r in rows: f.write('%d,%d,%d,%d\n' % r)
print('已存 spinlog.csv')
try:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    t = [r[0] for r in rows]
    plt.figure(figsize=(12, 4))
    for k, name in ((1, 'left'), (2, 'center'), (3, 'right')):
        plt.plot(t, [r[k] for r in rows], label=name, lw=2 if k == 2 else 1)
    plt.axhline(75, ls='--', c='gray'); plt.xlabel('ms'); plt.ylabel('calibrated reading (0-100)')
    plt.legend(); plt.tight_layout(); plt.savefig('spinlog.png'); print('已存 spinlog.png')
except ImportError:
    print('沒有 matplotlib，只輸出 csv')
