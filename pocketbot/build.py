"""
Pocketbot 韌體：命令列編譯與燒錄（取代 Microchip Studio，Windows 不用裝 make）
  python build.py           編譯出 pocket-bot.hex
  python build.py flash     編譯後用 ISP 燒錄器燒進去
  python build.py fuses     寫 fuse，只有全新晶片第一次需要（= 廠商 program-win.bat 第一行）
需要：avr-gcc、avr-objcopy、avrdude 在 PATH 裡
"""
import subprocess, sys, glob, os
HERE = os.path.dirname(os.path.abspath(__file__))
MCU = 'atmega328p'
CFLAGS = ['-mmcu=' + MCU, '-DF_CPU=8000000', '-D__STDC_LIMIT_MACROS', '-DNDEBUG', '-I' + os.path.join(HERE, 'src'),
          '-Os', '-std=gnu99', '-funsigned-char', '-funsigned-bitfields', '-ffunction-sections', '-fdata-sections',
          '-fpack-struct', '-fshort-enums', '-fcommon', '-Wall']
# 自動找工具鏈：PATH 裡沒有的話，往上兩層資料夾找 avr8-gnu-toolchain*\...\bin 和 avrdude.exe
import shutil
def _find_tools():
    want = ('avr-gcc', 'avr-gcc.exe', 'avrdude', 'avrdude.exe')
    for r in (os.path.dirname(HERE), os.path.dirname(os.path.dirname(HERE))):
        base = r.rstrip(os.sep).count(os.sep)
        for d, subs, files in os.walk(r):
            if d.count(os.sep) - base >= 5:
                subs[:] = []
            if any(f in want for f in files) and d not in os.environ['PATH']:
                os.environ['PATH'] = d + os.pathsep + os.environ['PATH']
if not (shutil.which('avr-gcc') and shutil.which('avrdude')):
    _find_tools()
AVRDUDE = ['avrdude', '-p', 'm328p', '-P', 'usb', '-c', 'avrispv2']

def run(cmd):
    print(' '.join(cmd) if len(cmd) < 12 else cmd[0] + ' ...')
    if subprocess.call(cmd) != 0:
        sys.exit('失敗：' + cmd[0])

def build():
    os.makedirs(os.path.join(HERE, 'build'), exist_ok=True)
    objs = []
    for c in sorted(glob.glob(os.path.join(HERE, 'src', '*', '*.c'))):
        o = os.path.join(HERE, 'build', os.path.basename(c)[:-2] + '.o')
        run(['avr-gcc'] + CFLAGS + ['-c', c, '-o', o]); objs.append(o)
    elf = os.path.join(HERE, 'build', 'pocket-bot.elf')
    hexf = os.path.join(HERE, 'pocket-bot.hex')
    run(['avr-gcc', '-mmcu=' + MCU, '-Wl,--gc-sections'] + objs + ['-lm', '-o', elf])
    run(['avr-objcopy', '-O', 'ihex', '-R', '.eeprom', elf, hexf])
    subprocess.call(['avr-size', elf])
    return hexf

if __name__ == '__main__':
    arg = sys.argv[1] if len(sys.argv) > 1 else ''
    if arg == 'fuses':
        run(AVRDUDE + ['-B', '4kHz', '-U', 'lfuse:w:0xce:m', '-U', 'hfuse:w:0xd1:m', '-U', 'efuse:w:0xff:m'])
    else:
        hexf = build()
        if arg == 'flash':
            run(AVRDUDE + ['-B', '1MHz', '-U', 'flash:w:' + hexf + ':i'])
        print('完成：', hexf)
