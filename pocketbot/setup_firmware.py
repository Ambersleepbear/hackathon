"""
把我們的 Sokoban 程式裝進 Midnight Make 廠商的 Pocketbot 韌體
  1. 下載廠商韌體：https://github.com/midnightmake/pocket-bot-downloads
     把裡面的 firmware/src 整個資料夾複製到這裡，變成 pocketbot/src
  2. python setup_firmware.py
做的事：複製 firmware/ 裡的 sokoban.c、sokoban.h、plan.h 到 src/programs/，
        並修改 src/core/main.c，把選單的程式 1（fence）換成 Sokoban（內容同 firmware/main.c.patch）
"""
import os, shutil, sys
HERE = os.path.dirname(os.path.abspath(__file__))
src = os.path.join(HERE, 'src')
if not os.path.isdir(os.path.join(src, 'programs')):
    sys.exit('找不到 src/programs：請先把廠商韌體的 firmware/src 複製到 pocketbot/src')
for f in ('sokoban.c', 'sokoban.h', 'plan.h'):
    shutil.copy(os.path.join(HERE, 'firmware', f), os.path.join(src, 'programs', f))
    print('複製', f)
p = os.path.join(src, 'core', 'main.c')
s = open(p, encoding='utf-8').read()
if 'runSokobanProgram' in s:
    print('main.c 已經改過了')
else:
    s = s.replace('#include "programs/visionclient.h"', '#include "programs/visionclient.h"\n#include "programs/sokoban.h"', 1)
    s = s.replace('else if(program == 1) runFenceProgram();',
                  'else if(program == 1) runSokobanProgram();   // 原本是 fence，換成我們的 Sokoban', 1)
    if 'runSokobanProgram' not in s:
        sys.exit('main.c 跟預期的不一樣，請照 firmware/main.c.patch 手動修改')
    open(p, 'w', encoding='utf-8').write(s)
    print('已修改 main.c')
print('完成，接著：python make_plan.py ... 然後 python build.py flash')
