#pragma once

#include <stdint.h>

// 方向：N = 畫面上方（格子座標 y 變小），順時針 E、S、W
#define DIR_N 0
#define DIR_E 1
#define DIR_S 2
#define DIR_W 3

// 步驟種類
#define OP_MOVE   1   // 轉向 arg 方向，前進一個交叉點
#define OP_PUSH   2   // 轉向 arg 方向，前進一個交叉點並把前面的瓶蓋推到下一個交叉點
#define OP_SIGNAL 3   // 用 IR 廣播「我完成進度 arg 了」
#define OP_WAIT   4   // 停下來，等另一台廣播進度 >= arg 才繼續
#define OP_SPINLOG 5  // 除錯：原地右轉 3 秒，把三顆感測器讀值記進 EEPROM（用 read_spinlog.py 讀回來）
#define OP_DRIVELOG 6 // 除錯：循線直走 3 秒（不停車），把三顆感測器的「原始」讀值記進 EEPROM

void runSokobanProgram();
