import numpy as np
W=0.675; ARM=1.45; B0=2.05; CELL=7.1
def black(x,y):
    nx=round(x/CELL)*CELL; ny=round(y/CELL)*CELL; u,v=x-nx,y-ny
    if (abs(u)<W and abs(v)<ARM) or (abs(v)<W and abs(u)<ARM): return True
    # 水平路（沿 x）：靠近 y=ny 的線、離最近交叉點 > B0
    if abs(v)<W and abs(u)>B0: return True
    if abs(u)<W and abs(v)>B0: return True
    return False
def sensors(ph,c,dx,D,S):
    a=np.radians(ph); out=[]
    for ox in (-S,0,S):
        oy=D
        x= ox*np.cos(a)+oy*np.sin(a); y=-ox*np.sin(a)+oy*np.cos(a)
        out.append(black(x+dx,y+c))
    return out
def turn(c,dx,D,S,windows,side=2):
    # 順時針轉，右感測器（side=2）：數 windows 個「黑→白」，略過開頭 20 度
    seen=0; inb=False
    for ph10 in range(200,3600):
        ph=ph10/10
        b=sensors(ph,c,dx,D,S)[side]
        if b and not inb: inb=True
        elif not b and inb:
            inb=False; seen+=1
            if seen==windows: return ph
    return None
worst={}
for D in (1.7,1.9,2.1):
  for S in (1.0,1.15,1.3):
    for c in np.arange(-0.6,0.61,0.2):
      for dx in (-0.3,0,0.3):
        for w,target in ((1,90),(2,180)):
          ph=turn(c,dx,D,S,w)
          err=None if ph is None else ph-target
          k=(w,)
          worst.setdefault(w,[]).append(err)
for w in worst:
    e=[x for x in worst[w] if x is not None]
    print('windows',w,'fails',sum(x is None for x in worst[w]),'err min/max/mean %.0f %.0f %.1f'%(min(e),max(e),np.mean(e)))
# 詳細：D=1.9,S=1.15
for c in np.arange(-0.6,0.61,0.2):
    print('c=%+.1f'%c, [turn(c,0,1.9,1.15,w) for w in (1,2)])
