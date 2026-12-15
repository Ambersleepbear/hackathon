"""
Pocketbot 韌體：命令列編譯與燒錄（取代 Microchip Studio，Windows 不用裝 make）
  python build.py           編譯出 pocket-bot.hex
  python build.py flash     編譯後用 ISP 燒錄器燒進去（預設 1MHz）
  python build.py flash 125kHz   燒錄速度連不上時改慢一點
  python build.py fuses     寫 fuse，只有全新晶片第一次需要（= 廠商 program-win.bat 第一行）
需要：avr-gcc、avr-objcopy、avrdude 在 PATH 裡
"""
import subprocess, sys, glob, os
HERE = os.path.dirname(os.path.abspath(__file__))
MCU = 'atmega328p'
CFLAGS = ['-mmcu=' + MCU, '-DF_CPU=8000000', '-D__STDC_LIMIT_MACROS', '-DNDEBUG', '-I' + os.path.join(HERE, 'src'),
          '-Os', '-std=gnu99', '-funsigned-char', '-funsigned-bitfields', '-ffunction-sections', '-fdata-sections',
          '-fpack-struct', '-fshort-enums', '-Wall',
          '-fcommon']   # 新版 gcc（10 以後）預設不允許多個檔案定義同名全域變數，廠商程式碼需要這個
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
            speed = sys.argv[2] if len(sys.argv) > 2 else '1MHz'
            run(AVRDUDE + ['-B', speed, '-U', 'flash:w:' + hexf + ':i'])
        print('完成：', hexf)
