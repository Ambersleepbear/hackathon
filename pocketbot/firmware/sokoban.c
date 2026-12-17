// Sokoban 執行程式：照 plan.h 的步驟在格子場地上走、推瓶蓋，並用 IR 跟另一台 Pocketbot 協調
// 循線、判斷交叉點、轉彎的做法直接沿用廠商的 gridnav.c
//
// 用法：先跑一次程式 0（line following）讓感測器自動校正並存進 EEPROM，
//       再把車子放在起點交叉點上、車頭朝 plan.h 指定的方向，選這個程式開跑

#include "programs/sokoban.h"
#include "programs/plan.h"

#include "drivers/linesensor.h"
#include "drivers/motor.h"
#include "drivers/led.h"
#include "drivers/button.h"
#include "drivers/clock.h"
#include "drivers/battery.h"

#include "irmini/irmini.h"

#include "util/store.h"
#include "util/util.h"

#include <avr/eeprom.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <stdlib.h>

// - - - 可調參數（實際上場地測過再調） - - - //

#define TURN_SPEED 22             // 原地旋轉速度（四輪原地轉要側滑，15 太小會卡住不動）
#define TURN_KICK 40              // 起轉時先用大一點的力量踢一下，克服靜摩擦
#define TURN_KICK_MS 80
#define MAX_SPEED 22              // 循線最高速度（drivelog 實測：15 太小，四輪車會卡住或原地抖動）
#define MIN_BASE 14               // 循線修正時，兩輪共同往前的速度至少這麼多，避免變成原地扭動不前進
#define MIN_LINE_THRESHOLD 25     // 校正後讀值 > 這個 = 看到線
#define BAR_MM 286                // 黑直條長度（0.1 mm），實測 28.6 mm
#define ARM_MM 145                // 十字從中心往外伸的長度（0.1 mm），實測 14.5 mm
#define SENSOR_TO_AXLE_MM 190     // 感測器到輪軸（前後兩組輪子中間）的距離（0.1 mm），實測約 19 mm
#define ARRIVE_MM 160             // 踩到十字前緣後再開多遠（0.1 mm）。理論上 = ARM_MM + SENSOR_TO_AXLE_MM = 33.5 mm，
                                  // 但實測會衝過頭約 18 mm（黑直條是在加速途中量的，速度被低估），所以實際用 16 mm。
                                  // 車身中間停在十字中心「前面」就調小、停在「後面」就調大
#define SPLIT_180 1               // 真的要轉 180 度時（例如往回推），拆成兩次 90 度
#define UTURN_SPEED 22             // 掉頭時每次 90 度的速度。試過 17（慢速）：太接近「剛好推得動」的力道，對電量超敏感（沒電時 650 ms 才 90 度、充飽電同樣時間轉到 120 度），改回跟一般轉彎一樣
#define UTURN90_MS 500             // 掉頭每次 90 度轉多久（ms），跟一般轉彎 TURN90_MS 一樣：掉頭轉不到 180 就加大、轉過頭就減小
#define UTURN_NUDGE_MS 90          // 掉頭兩次 90 度中間往前補多久（ms，力道 TURN_KICK）：掉頭後偏到右邊（第 2 次轉的反方向）就加大、偏到左邊就減小；0 = 不補
#define UTURN2_LESS_MS 60          // 掉頭的第 2 次 90 度少轉多久（ms）：前面往前補過一下、輪子已經「鬆開」，同樣時間會轉比較多。還是轉太多就加大
#define UTURN_PAUSE_MS 300         // 兩次 90 度中間停多久
#define REVERSE_INSTEAD_OF_180 0  // 往回走一格時改成倒車（1），不原地轉 180 度（0 = 舊做法）
#define REVERSE_EARLY_MM 60       // 倒車：黑直條還剩多少就停（0.1 mm），停太後面（退過頭）就加大、停太前面就減小
#define ARRIVE_CROSS_MM 60        // 備援判斷（三顆都黑 = 已在十字中間）之後再開多遠（0.1 mm）
#define CROSS_MIN_MS 30
#define ARRIVE_DEFAULT_MS 350     // 量不到黑直條時間時的預設值
#define TURN90_MS 500             // 轉 90 度要轉多久（ms，不含起轉的踢 80 ms）。實測 1000 ms 大多轉 180 度 → 500。轉不夠就加大、轉過頭就減小
#define TURN180_MS 1000           // 轉 180 度要轉多久（實測 1000 ms 大多剛好 180 度）
#define CAL_L_WHITE 640           // 寫死的校正值（原始讀值）：左感測器 白 / 黑
#define CAL_L_BLACK 810
#define CAL_C_WHITE 610           // 中間感測器
#define CAL_C_BLACK 830
#define CAL_R_WHITE 585           // 右感測器
#define CAL_R_BLACK 800
#define LOST_MS 1500              // 直走時三顆都白超過這麼久 = 迷路了，停下來（紅燈），避免原地亂轉或衝出場地
#define TURN_TIMEOUT_MS 4000      // 轉彎超過這麼久還沒對到線就放棄並停下（紅燈）
#define PUSH_MM 510               // 推瓶蓋：到交叉點後再往前推多遠（0.1 mm），讓瓶蓋中心到下一個交叉點。瓶蓋沒推到位就加大、推過頭就減小
#define BACKOFF_PCT 78            // 推完倒退的時間 = 往前推的時間 x 這個 %；倒退沒回到交叉點中心就調整
#define IR_REPEAT_MS 300          // 等待時每隔多久廣播一次自己的進度
#define WHITE_LEVEL 30            // 校正後讀值 < 這個 = 白
#define EDGE_DELTA 25             // 中間感測器升降超過這麼多才算「進／出黑線」（實測：進出黑線時變化 30~70）
#define SIDE_WHITE_LEVEL 45       // 數空隙時：左右感測器 < 這個算白
#define BAR_MIN_MS 60             // 黑直條要連續黑這麼久才算真的上了直條（直條 28.6 mm，走過去要好幾百 ms）
#define GAP_MIN_MS 15             // 三顆都白要持續多久才算一個空隙（太大會漏數、太小會多數）

#define ALIGN_PULSE 55     // 轉彎後對正：每次原地小轉的力道（PWM）
#define ALIGN_PULSE_MS 35  // 每次小轉多久（ms）；對正時左右來回抖就減小，轉不動就加大
#define ALIGN_MAX 15       // 最多小轉幾次
#define ALIGN_ENABLE 0     // 轉彎後對正：實測會把車轉歪（12/17 影片），先關掉；1 = 開
#define STALL_MS 800       // 感測器讀值多久沒變就算卡住（ms）；走過黑直條本身就要 430~660 ms（讀值也穩定），所以要比這長
#define STALL_KICK 45      // 卡住時踢一下的力道
#define STALL_KICK_MS 60
#define LOW_BATTERY_MV 3800 // 出發時電池低於這個就閃紅黃燈提醒（12/17：3.9 V 跑得好，3.7 V 開始變慢、推不動）
#define VERIFY_SPEED 16    // 轉彎後確認方向時的慢速
#define VERIFY_GAIN_PCT 55  // 確認方向時修正力道打幾折（%）：慢速時原本的力道太猛，會左右晃；還是晃就再減小、修不回來就加大
#define PUSH_GAIN_PCT 50    // 推瓶蓋時修正力道打幾折（%）：還是邊推邊晃就再減小、推歪了修不回來就加大
#define VERIFY_OK_MS 150   // 「中間黑、左右白」要持續多久才算對正
#define VERIFY_MAX_MS 1500 // 最多慢速多久（保護）
#define P_GAIN 0.25f   // 12/16 連環推成功時的值（試過 0.18：修正太弱，轉完角度偏就從側邊滑出線）
#define D_GAIN 0.1f

#define IR_MSG_CHECKPOINT 0xB0    // IR 訊息：[0xB0, 機器人 ID, 進度編號]
#define IR_BUF_LEN 8

// - - - 狀態 - - - //

static uint16_t sensors[NUM_LINE_SENSORS];
static uint16_t minReadings[NUM_LINE_SENSORS];
static uint16_t maxReadings[NUM_LINE_SENSORS];
static uint8_t heading;            // DIR_N / DIR_E / DIR_S / DIR_W
static uint8_t myCheckpoint;       // 自己最後完成的進度
static uint8_t otherCheckpoint;    // 收到的另一台進度
static uint8_t irBuffer[IR_BUF_LEN];
static uint8_t aborted;
static uint32_t barRefMs = 0;     // 直走（沒剛轉彎）時量到的黑直條時間的平均；推瓶蓋用這個換算距離
static uint8_t justTurned = 0;    // 這一段是不是剛轉完彎（轉完起步會擺頭修正，黑直條時間偏長）
static uint8_t legN = 0;          // 第幾段直走（記錄用）
#define LEGLOG_ADDR 0x300         // EEPROM 記錄（0x20 是廠商存機器人 ID 的地方，不能用）：+0~1 出發時電池 mV、+2 段數、+3~+34 每段黑直條時間（ms/4）、+35~+66 每段實際用的值（最多 32 段）
static uint32_t lastBarMs = 300;  // 最近一段量到的「走過黑直條花了多久」（ms），推瓶蓋時用來把距離換成時間
static uint32_t lastPos = 100;    // 循線：上一次線的位置（0 = 左、100 = 中、200 = 右）
static int32_t lastErr = 0;

// - - - 小工具 - - - //

static void stopMotors()
{
	motorLeft(0);
	motorRight(0);
}

static void showStep(uint8_t idx, uint8_t r, uint8_t g, uint8_t b)
{
	ledClear();
	ledSet(idx % NUM_LEDS, r, g, b);
	ledRefresh();
}

static void readCalibratedSensors()
{
	uint8_t i;
	lineSensorRead(sensors);
	for(i = 0; i < NUM_LINE_SENSORS; ++ i)
	{
		sensors[i] = clamp(sensors[i], minReadings[i], maxReadings[i]);
		sensors[i] = ((sensors[i] - minReadings[i]) * 100) / (maxReadings[i] - minReadings[i] + 1);
	}
}

// 按鈕 = 緊急停止
static uint8_t checkAbort()
{
	if(buttonDown())
	{
		stopMotors();
		_delay_ms(50);
		while(buttonDown());
		aborted = 1;
	}
	return aborted;
}

// 廠商 gridnav 的 PD 循線；三顆都白（黑線之間的空隙）時沿用上次的線位置直直衝過去
static int16_t followMax = MAX_SPEED;
static int16_t followGainPct = 100;   // 循線目前的最高速度（轉彎後確認方向時會先放慢）
static void followLine()
{
	uint32_t lineAvg = 0, lineSum = 0, linePos;
	uint8_t lineOn = 0, i;
	int32_t err, diff, base, left, right;

	for(i = 0; i < NUM_LINE_SENSORS; ++ i)
	{
		lineAvg += (uint32_t)sensors[i] * (i * 100);
		lineSum += sensors[i];
		if(sensors[i] > MIN_LINE_THRESHOLD) lineOn = 1;
	}
	if(lineSum > 0 && lineOn) { linePos = lineAvg / lineSum; lastPos = linePos; }
	else linePos = lastPos;

	err = (int32_t)linePos - 100;
	diff = (int32_t)(err * P_GAIN + (err - lastErr) * D_GAIN);
	diff = diff * followGainPct / 100;          // 轉彎後慢速確認方向時用比較小的修正，免得左右晃
	lastErr = err;
	base = followMax - labs(diff);
	if(base < MIN_BASE) base = MIN_BASE;
	left = clamp(base + diff, -followMax, followMax);
	right = clamp(base - diff, -followMax, followMax);

	// 防卡死：12/17 runlog 實測，循線要大轉向時（一輪 ~5、一輪 22）四輪在紙上側滑不動，
	// 感測器讀值 2 秒完全沒變 = 車子卡住。讀值 300 ms 沒什麼變化 → 兩輪同向踢一下（保留轉向方向）把它推開
	{
		static uint8_t s0, s1, s2;
		static uint32_t still;
		uint32_t now = clockMillis();
		if(abs((int)sensors[0] - s0) > 4 || abs((int)sensors[1] - s1) > 4 || abs((int)sensors[2] - s2) > 4 || still == 0)
		{
			s0 = sensors[0]; s1 = sensors[1]; s2 = sensors[2];
			still = now;
		}
		else if(now - still > STALL_MS)
		{
			motorLeft(diff > 0 ? STALL_KICK : STALL_KICK / 2);
			motorRight(diff > 0 ? STALL_KICK / 2 : STALL_KICK);
			_delay_ms(STALL_KICK_MS);
			still = clockMillis();
		}
	}
	motorLeft(left);
	motorRight(right);
}

// 倒退循線：線在右邊 → 車頭要往右 → 順時針轉 → 左輪「少退一點」、右輪「多退一點」，跟前進同一個式子，只是底速是負的
static void followLineReverse()
{
	uint32_t lineAvg = 0, lineSum = 0, linePos;
	uint8_t lineOn = 0, i;
	int32_t err, diff;
	for(i = 0; i < NUM_LINE_SENSORS; ++ i)
	{
		lineAvg += (uint32_t)sensors[i] * (i * 100);
		lineSum += sensors[i];
		if(sensors[i] > MIN_LINE_THRESHOLD) lineOn = 1;
	}
	if(lineSum > 0 && lineOn) { linePos = lineAvg / lineSum; lastPos = linePos; }
	else linePos = lastPos;
	err = (int32_t)linePos - 100;
	diff = (int32_t)(err * P_GAIN);
	if(diff > 8) diff = 8;
	if(diff < -8) diff = -8;
	motorLeft(-MAX_SPEED + diff);
	motorRight(-MAX_SPEED - diff);
}

// - - - IR 協調 - - - //

static void broadcastCheckpoint()
{
	uint8_t msg[3] = { IR_MSG_CHECKPOINT, PLAN_ROBOT_ID, myCheckpoint };
	irmSendBlocking(msg, 3);
}

static void pollIR()
{
	if(irmHasRX())
	{
		if(irmGetRXLength() >= 3 && irBuffer[0] == IR_MSG_CHECKPOINT && irBuffer[1] != PLAN_ROBOT_ID)
		{
			if(irBuffer[2] > otherCheckpoint) otherCheckpoint = irBuffer[2];
		}
		irmClearRX();
	}
	irmClearError();
}

// - - - 動作 - - - //

#define SPINLOG_ADDR 0x40
#define SPINLOG_N 300
#define SPINLOG_DT_MS 10

// 整趟記錄（除錯用）：程式 1 從頭到尾，每個循環都把「左、中、右、目前在做什麼」記下來，跑完寫進 EEPROM
// 出問題時馬上用燒錄器讀回來（read_spinlog.py），就能看到整趟每一步的感測器讀值
// 目前在做什麼（code）：0~3 = 直走的 4 個階段（等空隙1 / 等直條 / 等空隙2 / 等十字），4 = 開往十字中心，5 = 轉彎等離開線，6 = 轉彎等下一條線
#define RUNLOG 1
#define RUNLOG_N 200                 // 先記在 RAM（不拖慢迴圈），跑完再一次寫進 EEPROM
#define RUNLOG_DT_MS 25              // 每 25 ms 記一筆，200 筆 = 5 秒
static uint16_t tlogN;
static uint32_t logFirstMs, logLastMs;
#if RUNLOG
static uint8_t runBuf[RUNLOG_N][3];
#endif
static void runLogSample(uint8_t code)
{
#if RUNLOG
	static uint32_t last;
	uint16_t k;
	if(tlogN > 0 && clockMillis() - last < RUNLOG_DT_MS) return;   // 固定每 25 ms 記一筆
	last = clockMillis();
	if(tlogN == 0) logFirstMs = last;
	k = tlogN % RUNLOG_N;                                          // 環狀：滿了就蓋掉最舊的 → 保留「最後 5 秒」（出錯通常在後面）
	runBuf[k][0] = (uint8_t)sensors[0];
	runBuf[k][1] = (uint8_t)sensors[1];
	runBuf[k][2] = (uint8_t)((sensors[2] & 0xF8) | (code & 7));   // 右感測器的最低 3 bit 拿來記 code
	tlogN ++;
	logLastMs = last;
#endif
}
static uint32_t runStart;
static void runLogFinish()
{
#if RUNLOG
	uint16_t i, n = tlogN < RUNLOG_N ? tlogN : RUNLOG_N, start = tlogN < RUNLOG_N ? 0 : tlogN % RUNLOG_N;
	// 記錄的是最後 n 筆：t = 這 n 筆涵蓋的時間（讓 read_spinlog.py 算出正確的間隔）
	uint32_t t = (tlogN <= RUNLOG_N) ? (logLastMs - logFirstMs) : (uint32_t)(n - 1) * (logLastMs - logFirstMs) / (tlogN - 1);
	for(i = 0; i < n; ++ i)
	{
		uint16_t k = (start + i) % RUNLOG_N;
		eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 2 + i * 3), runBuf[k][0]);
		eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 3 + i * 3), runBuf[k][1]);
		eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 4 + i * 3), runBuf[k][2]);
	}
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 4), (uint8_t)(t & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 3), (uint8_t)(t >> 8));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 2), (uint8_t)(n & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 1), (uint8_t)(n >> 8));
	eeprom_update_byte((uint8_t*)SPINLOG_ADDR, 0xA8);
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 1), 0x5D);
#endif
}

// 原地轉到指定方向（N=0 E=1 S=2 W=3，順時針）
//
// 改成「轉固定時間」，不看感測器：
//   路口附近黑白圖案太複雜（十字 + 6 mm 空隙 + 直條），停車位置差幾 mm 感測器讀值就完全不同，
//   靠感測器「認新的路」會出現 180 / 360 / 450 度這種大錯。
//   但轉完後的循線可以修正約 ±35~40 度的偏差（感測器離直條開頭只有 ~2 mm，左右感測器涵蓋 ±11.5 mm），
//   所以只要轉到「大約」90 度就夠了。轉速會因為輪子卡紙有 ±15% 左右的差異，在可修正的範圍內。
//   TURN90_MS 要實測調整：轉不到 90 度就加大，轉過頭就減小。
static uint8_t slowTurn = 0, uturnSecond = 0;
static void turnTo(uint8_t dir)
{
	uint8_t d = (dir - heading + 4) % 4;
	uint32_t t0, dur;
	if(d == 0) return;
	if(d == 2 && SPLIT_180)                       // 掉頭：拆成兩次「慢速」90 度、中間停一下（一次轉太久、太快會越轉越滑、離開交叉點）
	{
		slowTurn = 1;
		turnTo((heading + 1) % 4);
		_delay_ms(UTURN_PAUSE_MS);
		// 轉的時候車子會往後滑（12/17 實測：掉頭會退出交叉點）。
		// 第 1 次 90 度往後滑的方向，掉頭後剛好是前後方向，下一段走的時候會自己對齊，不要緊；
		// 第 2 次 90 度往後滑的方向，掉頭後變成「左右偏」，就會脫軌。所以中間先往前補一點，抵銷第 2 次的後滑
		if(UTURN_NUDGE_MS)
		{
			motorLeft(TURN_KICK); motorRight(TURN_KICK);
			_delay_ms(UTURN_NUDGE_MS);
			stopMotors();
			_delay_ms(150);
		}
		uturnSecond = 1;
		turnTo(dir);
		uturnSecond = 0;
		slowTurn = 0;
		return;
	}
	dur = (d == 2) ? TURN180_MS : (slowTurn ? (uturnSecond ? UTURN90_MS - UTURN2_LESS_MS : UTURN90_MS) : TURN90_MS);
	if(d == 3) { motorLeft(-TURN_KICK); motorRight(TURN_KICK); }     // 先踢一下，克服靜摩擦
	else       { motorLeft(TURN_KICK);  motorRight(-TURN_KICK); }
	_delay_ms(TURN_KICK_MS);
	{
		int16_t sp = slowTurn ? UTURN_SPEED : TURN_SPEED;
		if(d == 3) { motorLeft(-sp); motorRight(sp); }   // 左轉
		else       { motorLeft(sp);  motorRight(-sp); }  // 右轉（含 180）
	}
	ledClear(); ledSet(3, 0, 30, 30); ledRefresh();                  // 除錯：青燈 = 轉彎中
	t0 = clockMillis();
	while(!checkAbort() && clockMillis() - t0 < dur)
	{
		readCalibratedSensors();
		runLogSample(5);
	}
	stopMotors();
	_delay_ms(100);                                                   // 停穩再走
	heading = dir;
	justTurned = 1;
}

// 沿線前進到下一個交叉點
// 場地每一段路是：交叉塊 → 白 → 黑直條 → 白 → 下一個交叉塊
// 廠商原本用「三顆都黑」判斷交叉點，但場地邊緣的 T 字塊、角落的 L 字塊外側沒有黑色，
// 外側那顆感測器永遠看不到黑，車子就一路衝出去。所以改成數白色空隙：
// 數到第 2 個空隙之後，中間那顆再看到黑 = 到了下一個交叉點（三顆都黑也算，作為備援）
// 轉彎後對正：計時轉彎不一定剛好 90 度，帶著角度誤差出發，循線一修正車身就往側邊滑出去。
// 在交叉點中心時感測器剛好在白色空隙裡（離中心 19 mm，十字手臂只到 14.5 mm），看不到線，
// 所以先慢慢往前爬 ~2 mm 讓感測器壓上黑直條，停下來，再用「原地小轉」把黑直條夾到中間那顆底下：
// 右邊比較黑 → 線在右邊 → 往右轉一點；左邊比較黑 → 往左轉一點；左右都白、中間黑 = 對正了
static void alignOnBar()
{
	uint8_t i;
	uint32_t t0;
	motorLeft(TURN_KICK); motorRight(TURN_KICK);
	_delay_ms(50);
	motorLeft(16); motorRight(16);
	t0 = clockMillis();
	while(!checkAbort() && clockMillis() - t0 < 500)
	{
		readCalibratedSensors();
		runLogSample(6);
		if(sensors[0] > 60 || sensors[1] > 60 || sensors[2] > 60) break;
	}
	stopMotors();
	_delay_ms(60);
	for(i = 0; i < ALIGN_MAX && !checkAbort(); ++ i)
	{
		readCalibratedSensors();
		runLogSample(7);
		if(sensors[1] > 60 && sensors[0] < 40 && sensors[2] < 40) break;      // 對正
		if(sensors[0] < 30 && sensors[1] < 30 && sensors[2] < 30) break;      // 什麼都沒看到：交給循線
		ledClear(); ledSet(3, 30, 0, 30); ledRefresh();                       // 除錯：第 4 顆紫燈 = 對正中
		if(sensors[2] > sensors[0]) { motorLeft(ALIGN_PULSE);  motorRight(-ALIGN_PULSE); }   // 往右小轉
		else                        { motorLeft(-ALIGN_PULSE); motorRight(ALIGN_PULSE);  }   // 往左小轉
		_delay_ms(ALIGN_PULSE_MS);
		stopMotors();
		_delay_ms(60);
	}
}

static void forwardOneNode()
{
	// 狀態：0 等第 1 個空隙 → 1 等黑直條 → 2 等第 2 個空隙 → 3 等下一個十字的前緣
	// 每個狀態都要「持續一段時間」才算數，避免感測器剛好壓在黑白交界時閃一下就被誤判
	//（實測：從交叉點中心出發時感測器就在 6 mm 的白色空隙裡，一開動就碰到黑直條的邊緣，很容易閃）
	uint8_t state = 0, allWhite, isBlack, ok, cBlack;
	uint16_t cExt;
	uint32_t okSince = 0, whiteSince = 0, since, barStart = 0, arriveMs = ARRIVE_DEFAULT_MS, crossSince = 0, verifyOkSince, verifyStart;
	uint8_t verifying;

	lastPos = 100;                    // 每段開始都假設線在正中間，不沿用上一段（轉彎前）的記憶
	lastErr = 0;

	// 從交叉點中心出發時，感測器停在 6 mm 的白色空隙裡、離黑直條只剩 1.5 mm，
	// 一開動幾乎馬上就壓到直條，來不及「白 15 ms」→ 第 1 個空隙會漏數，變成多走一格（實測約 5 次 1 次）。
	// 所以出發前先看一眼：已經在白色上，就直接當作第 1 個空隙已經找到
	readCalibratedSensors();
	cBlack = sensors[1] > 50;          // 中間感測器目前算黑還是白（之後用「相對變化」更新，見下面）
	cExt = sensors[1];
	// 只看中間那顆：12/17 runlog，迴轉 180 度後車身偏一點，右邊感測器碰到旁邊的黑色讀到 48（門檻 45），
	// 被判成「不在空隙」→ 從狀態 0 開始 → 多數一段黑 → 停在下一格再過去半格（走一格半後脫軌）
	if(!cBlack) state = 1;
	if(justTurned && ALIGN_ENABLE)
	{
		alignOnBar();                  // 已經爬上黑直條：直接從「等黑直條」開始
		readCalibratedSensors();
		cBlack = sensors[1] > 50;
		cExt = sensors[1];
		state = 1;
	}

	// 轉彎後先「確認方向」再全速走：計時轉彎不一定剛好 90 度。
	// 在交叉點中心時感測器剛好在白色空隙裡（看不到線），所以先慢慢開、讓感測器壓上黑直條，
	// 一邊慢速循線把車身擺正，直到「中間黑、左右都白」穩定一段時間（= 車身已經跟線平行）才恢復全速
	verifying = justTurned;
	verifyOkSince = 0;
	verifyStart = clockMillis();
	if(verifying) { followMax = VERIFY_SPEED; followGainPct = VERIFY_GAIN_PCT; }
	while(!checkAbort())
	{
		readCalibratedSensors();
		if(verifying)
		{
			if(sensors[1] > 60 && sensors[0] < 30 && sensors[2] < 30)
			{
				if(verifyOkSince == 0) verifyOkSince = clockMillis();
			}
			else verifyOkSince = 0;
			if((verifyOkSince && clockMillis() - verifyOkSince >= VERIFY_OK_MS) || clockMillis() - verifyStart > VERIFY_MAX_MS || state >= 3)
			{
				verifying = 0;
				followMax = MAX_SPEED;
				followGainPct = 100;
			}
		}
		followLine();
		pollIR();
		runLogSample(state);

		// 中間感測器的黑白用「相對變化」判斷，不用固定門檻：
		//   runlog 實測：車子偏一點時，中間感測器只壓到黑直條的一部分，直條只讀到 ~72（固定門檻 85 會整條漏掉）；
		//   drivelog 實測：車子置中時直條讀 99，但 6 mm 的空隙只降到 36~63（讀不到全白）。
		//   兩種情況共同點：進出黑線時讀值都會「明顯」升降。所以：
		//   目前是黑 → 記住最高值，讀值比最高值低 EDGE_DELTA 以上 = 變白；目前是白 → 記住最低值，比最低值高 EDGE_DELTA 以上 = 變黑
		if(cBlack) { if(sensors[1] > cExt) cExt = sensors[1]; if(sensors[1] + EDGE_DELTA < cExt) { cBlack = 0; cExt = sensors[1]; } }
		else       { if(sensors[1] < cExt) cExt = sensors[1]; if(sensors[1] > cExt + EDGE_DELTA) { cBlack = 1; cExt = sensors[1]; } }
		// 空隙 = 中間變白，而且左右兩顆也是白的（在十字上左右會壓到十字的橫向手臂）
		allWhite = !cBlack && sensors[0] < SIDE_WHITE_LEVEL && sensors[2] < SIDE_WHITE_LEVEL;
		isBlack = cBlack;

		// 除錯燈號：前三顆藍燈 = 目前狀態（1 顆 = 找到第 1 個空隙、2 顆 = 在黑直條上、3 顆 = 找到第 2 個空隙）；白色上最後一顆亮紅燈
		ledClear();
		if(state >= 1) ledSet(0, 0, 0, 40);
		if(state >= 2) ledSet(1, 0, 0, 40);
		if(state >= 3) ledSet(2, 0, 0, 40);
		if(allWhite) ledSet(4, 40, 0, 0);
		ledRefresh();

		// 迷路保護：白太久
		if(allWhite) { if(whiteSince == 0) whiteSince = clockMillis(); }
		else whiteSince = 0;
		if(whiteSince && clockMillis() - whiteSince > LOST_MS) { aborted = 1; break; }

		// 這個狀態要等的條件
		// 備援：在「等黑直條 / 等第 2 個空隙」時三顆都壓到黑 = 其實已經在十字中間了（前面少數或多數了一段）
		// → 直接當作到了，用比較短的距離開到中心（感測器已經在十字中心附近，不是前緣）
		if((state == 1 || state == 2) && sensors[0] > 60 && sensors[1] > 60 && sensors[2] > 60)
		{
			if(crossSince == 0) crossSince = clockMillis();
			if(clockMillis() - crossSince >= CROSS_MIN_MS)
			{
				arriveMs = ((barRefMs ? barRefMs : lastBarMs) * ARRIVE_CROSS_MM) / BAR_MM;
				break;
			}
		}
		else crossSince = 0;
		ok = (state == 0 || state == 2) ? allWhite : isBlack;
		if(!ok) { okSince = 0; continue; }
		if(okSince == 0) okSince = clockMillis();
		if(clockMillis() - okSince < ((state == 1) ? BAR_MIN_MS : GAP_MIN_MS)) continue;

		if(state == 1) barStart = okSince;                                 // 黑直條從 okSince 開始
		if(state == 2 && barStart)                                         // 第 2 個空隙從 okSince 開始 → 黑直條花了多久
		{
			lastBarMs = okSince - barStart;
			if(!justTurned)
				barRefMs = barRefMs ? (barRefMs * 3 + lastBarMs) / 4 : lastBarMs;
			// 剛轉完彎時有先爬上直條一小段，量到的直條時間偏短 → 用直走時的平均
			{
				// 量到的黑直條時間「太短」（比平均短 25% 以上）不可信 → 改用平均，避免停太早。
				// 「太長」不改：runlog 實測轉彎後那段車子擺頭、真的比較慢（600 ms vs 直走 430 ms），
				// 到中心那段也一樣慢，用平均反而停太早（12/17 停不夠前面就是這樣）
				uint32_t b = lastBarMs;
				// 轉彎後黑直條有一段是慢速確認方向時走的，時間偏長 → 用直走時的平均；
				// 但平均本身也可能偏慢（12/17：沒電時第 1 段量到 952 ms，害下一段停過頭）→ 取兩者較短的
				if(justTurned && barRefMs && barRefMs < b) b = barRefMs;
				if(barRefMs && b * 4 < barRefMs * 3) b = barRefMs;
				arriveMs = b * ARRIVE_MM / BAR_MM;
				if(legN < 32)
				{
					eeprom_update_byte((uint8_t*)(LEGLOG_ADDR + 3 + legN), (uint8_t)(lastBarMs / 4 > 255 ? 255 : lastBarMs / 4));
					eeprom_update_byte((uint8_t*)(LEGLOG_ADDR + 35 + legN), (uint8_t)(b / 4 > 255 ? 255 : b / 4));
					legN ++;
					eeprom_update_byte((uint8_t*)(LEGLOG_ADDR + 2), legN);
				}
			}
		}
		if(state == 3) break;                                              // 踩到下一個十字的前緣
		state ++;
		okSince = 0;
	}
	// 現在中間感測器剛踩到下一個十字的前緣（離交叉點中心 14.5 mm），輪軸還在後面 19 mm。
	// 要讓輪軸停在交叉點中心（轉彎才轉得準），還要再前進 14.5 + 19 = 33.5 mm。
	// 速度用剛剛經過的黑直條（28.6 mm）花了多久來估，這樣電量、輪子卡不卡都會自動跟著調整
	ledClear(); ledSet(4, 0, 30, 0); ledRefresh();  // 除錯：最下面綠燈 = 正在開到交叉點中心
	// 這一段不循線、直直開：在十字上左右手臂會讓循線以為線偏了而轉向、減速。
	// 場地邊緣的 T 字塊只有一邊有手臂，偏得更明顯 → 速度變慢、停太早（12/17 runlog：
	// 停車時右邊感測器還壓在 T 字的手臂上，輪軸離中心還差 ~1 cm，右轉後就找不到線）
	motorLeft(MAX_SPEED); motorRight(MAX_SPEED);
	since = clockMillis();
	while(!aborted && !checkAbort())
	{
		readCalibratedSensors();
		runLogSample(4);
		if(clockMillis() - since >= arriveMs) break;
	}
	stopMotors();
	justTurned = 0;
	followMax = MAX_SPEED; followGainPct = 100;
}

// 推瓶蓋：瓶蓋在前方交叉點上。車子走到那個交叉點（輪軸在中心）時，瓶蓋被頂在車頭前面，
// 瓶蓋中心大約在輪軸前方 41 mm（車頭離輪軸 ~26 mm + 瓶蓋半徑 ~15 mm），離下一個交叉點還差 71 - 41 = 30 mm。所以：
//   1. 繼續循線往前推 PUSH_MM（30 mm），瓶蓋到下一個交叉點中心
//   2. 直直倒退同樣的距離，輪軸回到這個交叉點中心
// 距離換成時間：用這一段剛量到的「走過黑直條花了多久」估速度（跟停車一樣）
// 往回走一格 = 倒車一格（車頭方向不變）。
// 原地轉 180 度要轉很久，四輪在紙上側滑，轉完輪軸常常已經離開交叉點（12/17 實測：轉完就偏，下一步跑錯方向）。
// 倒車時感測器還在車頭、壓在線上，可以循線，也能數黑白：
//   起點感測器在這個十字外圍的白色空隙 → 這個十字（黑）→ 空隙（白）→ 黑直條（黑）→ 空隙（白）
//   感測器回到上一個十字外圍的空隙時，輪軸剛好在上一個交叉點中心 → 停
static void reverseOneNode()
{
	uint8_t state = 0, cBlack, ok;
	uint16_t cExt;
	uint32_t okSince = 0, t0 = clockMillis(), barStart = 0, stopAt = 0;
	lastPos = 100; lastErr = 0;
	readCalibratedSensors();
	cBlack = sensors[1] > 50;
	cExt = sensors[1];
	ledClear(); ledSet(4, 30, 30, 30); ledRefresh();                 // 除錯：最下面白燈 = 倒車
	while(!checkAbort())
	{
		readCalibratedSensors();
		followLineReverse();
		runLogSample(state == 3 ? 4 : state);
		if(cBlack) { if(sensors[1] > cExt) cExt = sensors[1]; if(sensors[1] + EDGE_DELTA < cExt) { cBlack = 0; cExt = sensors[1]; } }
		else       { if(sensors[1] < cExt) cExt = sensors[1]; if(sensors[1] > cExt + EDGE_DELTA) { cBlack = 1; cExt = sensors[1]; } }
		if(clockMillis() - t0 > 6000) { aborted = 1; break; }         // 保護：倒太久
		if(stopAt && clockMillis() >= stopAt) break;
		// 0 等這個十字（黑）→ 1 等空隙（白）→ 2 等黑直條（黑）→ 3 等直條結束（白）
		ok = (state == 0 || state == 2) ? cBlack : !cBlack;
		if(!ok) { okSince = 0; continue; }
		if(okSince == 0) okSince = clockMillis();
		if(clockMillis() - okSince < ((state == 2) ? BAR_MIN_MS : GAP_MIN_MS)) continue;
		if(state == 2)
		{
			barStart = okSince;
			// 也用時間保底：黑直條走完預計要 barRefMs（往前量的），提早 REVERSE_EARLY_MM 停
			if(barRefMs) stopAt = barStart + barRefMs * (BAR_MM - REVERSE_EARLY_MM) / BAR_MM;
		}
		if(state == 3) break;                                          // 直條結束、進入上一個十字外圍的空隙
		state ++;
		okSince = 0;
	}
	stopMotors();
	_delay_ms(100);
	justTurned = 1;                                                    // 下一段起步可能有點偏，不拿來算平均
}

static void pushOneNode()
{
	uint32_t t0, ms;
	uint8_t pBlack, entered;
	uint16_t pExt;
	forwardOneNode();
	if(aborted) return;
	ms = (barRefMs ? barRefMs : lastBarMs) * PUSH_MM / BAR_MM;       // 剛轉完彎量到的偏長，用直走時的平均
	ledClear(); ledSet(4, 30, 0, 30); ledRefresh();                  // 除錯：紫燈 = 推瓶蓋
	// 推的時候順便數：感測器往前「進入」了幾段黑色（例如黑直條、下一個十字），倒退時就要「離開」同樣幾段
	readCalibratedSensors();
	pBlack = sensors[1] > 50; pExt = sensors[1]; entered = 0;
	followGainPct = PUSH_GAIN_PCT;                                    // 推的時候修正放輕：瓶蓋在前面頂著，修太猛會左右晃
	t0 = clockMillis();
	while(!checkAbort() && clockMillis() - t0 < ms)
	{
		readCalibratedSensors();
		followLine();
		runLogSample(4);
		if(pBlack) { if(sensors[1] > pExt) pExt = sensors[1]; if(sensors[1] + EDGE_DELTA < pExt) { pBlack = 0; pExt = sensors[1]; } }
		else       { if(sensors[1] < pExt) pExt = sensors[1]; if(sensors[1] > pExt + EDGE_DELTA) { pBlack = 1; pExt = sensors[1]; entered ++; } }
	}
	followGainPct = 100;
	stopMotors();
	_delay_ms(100);
	ledClear(); ledSet(4, 30, 30, 0); ledRefresh();                  // 除錯：黃燈 = 倒退
	// 倒退：直直退（不循線），用感測器決定停在哪裡。
	//   試過倒退循線（12/17）：會越退越偏（倒退時感測器在「後面」，用它修方向本來就不穩定），所以方向不修。
	//   推的時候感測器往前進入了 entered 段黑色（黑直條、可能還有下一個十字）；倒退時離開同樣段數，
	//   最後一次「黑 → 白」就是回到交叉點外圍的空隙 → 輪軸回到交叉點中心 → 停。
	//   （上一版用「60% 時間後找直條結束」：充飽電車子變快，直條剛好在 60% 前就結束、沒抓到，一路退過頭）
	{
		uint32_t expect = ms * BACKOFF_PCT / 100, whiteSince = 0;
		uint8_t cBlack, left = entered;
		uint16_t cExt;
		// 起始黑/白沿用推的時候最後的判斷（不要重新用門檻判）：12/17 推完剛好停在空隙邊緣，讀值 46~51 灰灰的，
		// 重新判成「黑」→ 倒退一點點就算「離開了一段黑」→ 馬上停，車子停在黑直條上
		cBlack = pBlack; cExt = pExt;
		motorLeft(-TURN_KICK); motorRight(-TURN_KICK);
		_delay_ms(50);
		motorLeft(-MAX_SPEED); motorRight(-MAX_SPEED);
		t0 = clockMillis();
		while(!checkAbort())
		{
			readCalibratedSensors();
			runLogSample(cBlack ? 7 : 6);   // 紀錄：6 = 倒退中看到白、7 = 倒退中看到黑
			if(cBlack) { if(sensors[1] > cExt) cExt = sensors[1]; if(sensors[1] + EDGE_DELTA < cExt) { cBlack = 0; cExt = sensors[1]; if(left) left --; } }
			else       { if(sensors[1] < cExt) cExt = sensors[1]; if(sensors[1] > cExt + EDGE_DELTA) { cBlack = 1; cExt = sensors[1]; } }
			if(clockMillis() - t0 > expect * 3 / 2) break;               // 保護：最多退預計時間的 1.5 倍
			if(entered == 0) { if(clockMillis() - t0 >= expect) break; continue; }   // 推的時候沒數到黑色：照時間退
			if(left || cBlack) { whiteSince = 0; continue; }
			if(whiteSince == 0) whiteSince = clockMillis();
			if(clockMillis() - whiteSince >= GAP_MIN_MS) break;
		}
	}
	stopMotors();
	_delay_ms(100);
}

// 除錯：原地右轉並記錄感測器讀值到 EEPROM
// 從 SPINLOG_ADDR 開始，每 SPINLOG_DT_MS 記一筆（左、中、右各 1 byte，0~100），共 SPINLOG_N 筆
// 開頭先寫 2 byte 標記 0xA5 0x5A，讀回來時用來確認有記到
static void spinLog()
{
	uint16_t i, addr = SPINLOG_ADDR + 2;
	uint32_t t;
	ledClear(); ledSet(3, 30, 30, 0); ledRefresh();      // 黃燈 = 記錄中
	motorLeft(TURN_SPEED); motorRight(-TURN_SPEED);
	t = clockMillis();
	for(i = 0; i < SPINLOG_N && !checkAbort(); ++ i)
	{
		readCalibratedSensors();
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)sensors[0]);
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)sensors[1]);
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)sensors[2]);
		while(clockMillis() - t < (uint32_t)(i + 1) * SPINLOG_DT_MS);   // 固定取樣間隔
	}
	stopMotors();
	t = clockMillis() - t;                                                // 實際花了多久（寫 EEPROM 很慢，每筆其實不只 10 ms）
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 4), (uint8_t)(t & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 3), (uint8_t)(t >> 8));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 2), (uint8_t)(i & 0xff));   // 實際記了幾筆（中途被按鈕停掉時會比較少）
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 1), (uint8_t)(i >> 8));
	eeprom_update_byte((uint8_t*)SPINLOG_ADDR, 0xA5);
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 1), 0x5A);
}

// 除錯：循線直走並記錄「原始」讀值（ADC / 4，0~255），用來檢查校正值對不對
// 標記 0xA6 0x5B（跟 spinlog 不同），資料格式相同
static void driveLog()
{
	uint16_t i, addr = SPINLOG_ADDR + 2, raw[NUM_LINE_SENSORS];
	uint32_t t;
	ledClear(); ledSet(3, 30, 30, 0); ledRefresh();      // 黃燈 = 記錄中
	lastPos = 100; lastErr = 0;
	t = clockMillis();
	for(i = 0; i < SPINLOG_N && !checkAbort(); ++ i)
	{
		lineSensorRead(raw);
		readCalibratedSensors();
		followLine();
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)(raw[0] >> 2));
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)(raw[1] >> 2));
		eeprom_update_byte((uint8_t*)(addr ++), (uint8_t)(raw[2] >> 2));
		while(clockMillis() - t < (uint32_t)(i + 1) * SPINLOG_DT_MS);
	}
	stopMotors();
	t = clockMillis() - t;                                                // 實際花了多久（寫 EEPROM 很慢，每筆其實不只 10 ms）
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 4), (uint8_t)(t & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 3), (uint8_t)(t >> 8));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 2), (uint8_t)(i & 0xff));
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR - 1), (uint8_t)(i >> 8));
	eeprom_update_byte((uint8_t*)SPINLOG_ADDR, 0xA6);
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 1), 0x5B);
}

// 等另一台的進度到 k
static void waitFor(uint8_t k)
{
	uint32_t last = 0;
	stopMotors();
	while(otherCheckpoint < k && !checkAbort())
	{
		pollIR();
		if(clockMillis() - last > IR_REPEAT_MS)
		{
			broadcastCheckpoint();       // 對方可能也在等我
			last = clockMillis();
		}
		showStep(k, 40, 20, 0);          // 黃燈 = 等待中
	}
}

// - - - 主程式 - - - //

void runSokobanProgram()
{
	uint8_t i, op, arg;
	uint32_t t;

	ledClear(); ledRefresh();
	stopMotors();
	motorUseHardBrake(1);
	irmInit(irBuffer, IR_BUF_LEN);

	eeprom_read_block(minReadings, (const void*)STORE_MIN_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);
	eeprom_read_block(maxReadings, (const void*)STORE_MAX_READING_SENSOR_1_ADDR, sizeof(uint16_t) * NUM_LINE_SENSORS);

	// 用程式 0 校正存在 EEPROM 的值；但程式 0 偶爾會校正失敗（12/15：中間感測器的「黑」只記到 717~740），
	// 所以檢查一下：三顆都「黑白差夠大、數字合理」才用，否則改用寫死的典型值，並亮一下黃燈提醒
	{
		uint8_t ok = 1, i;
		for(i = 0; i < NUM_LINE_SENSORS; ++ i)
			if(minReadings[i] < 300 || maxReadings[i] > 1000 || maxReadings[i] < minReadings[i] + 150) ok = 0;
		if(!ok)
		{
			minReadings[0] = CAL_L_WHITE; maxReadings[0] = CAL_L_BLACK;
			minReadings[1] = CAL_C_WHITE; maxReadings[1] = CAL_C_BLACK;
			minReadings[2] = CAL_R_WHITE; maxReadings[2] = CAL_R_BLACK;
			ledClear(); for(i = 0; i < 5; ++ i) ledSet(i, 30, 30, 0); ledRefresh();
			_delay_ms(500);
			ledClear();
		}
	}
	ledRefresh();

	heading = PLAN_START_HEADING;
	tlogN = 0;
	runStart = clockMillis();
	batteryInit(); batteryRead();
	eeprom_update_word((uint16_t*)LEGLOG_ADDR, batteryGetMillivolts());
	if(batteryGetMillivolts() < LOW_BATTERY_MV)          // 電量偏低：紅黃燈閃 3 次提醒（還是會跑）
	{
		uint8_t k, j;
		for(k = 0; k < 3; ++ k)
		{
			ledClear(); for(j = 0; j < 5; ++ j) ledSet(j, 40, (j & 1) ? 30 : 0, 0); ledRefresh();
			_delay_ms(250);
			ledClear(); ledRefresh();
			_delay_ms(250);
		}
	}
	eeprom_update_byte((uint8_t*)(LEGLOG_ADDR + 2), 0);
	legN = 0; barRefMs = 0;
	myCheckpoint = 0;
	otherCheckpoint = 0;
	aborted = 0;
	_delay_ms(500);                       // 讓手離開

	for(i = 0; i < PLAN_LEN && !aborted; ++ i)
	{
		op = pgm_read_byte(&PLAN[i][0]);
		arg = pgm_read_byte(&PLAN[i][1]);
		showStep(i, 0, 30, 0);            // 綠燈 = 第幾步（5 顆輪流）
		if(op == OP_MOVE && REVERSE_INSTEAD_OF_180 && ((arg - heading + 4) % 4) == 2) reverseOneNode();   // 往回走一格：倒車，不原地轉 180
		else if(op == OP_MOVE)   { turnTo(arg); forwardOneNode(); }
		else if(op == OP_PUSH)   { turnTo(arg); pushOneNode(); }
		else if(op == OP_SIGNAL) { myCheckpoint = arg; broadcastCheckpoint(); broadcastCheckpoint(); }
		else if(op == OP_WAIT)   { waitFor(arg); }
		else if(op == OP_SPINLOG) { spinLog(); }
		else if(op == OP_DRIVELOG) { driveLog(); }
	}
	stopMotors();
	runLogFinish();

	// 結束：藍燈全亮（被按鈕中斷則紅燈），持續廣播最後進度，避免另一台還在等
	for(i = 0; i < NUM_LEDS; ++ i) ledSet(i, aborted ? 40 : 0, 0, aborted ? 0 : 40);
	ledRefresh();
	t = clockMillis();
	while(!aborted && clockMillis() - t < 10000)
	{
		broadcastCheckpoint();
		_delay_ms(IR_REPEAT_MS);
		if(buttonDown()) break;
	}
	while(buttonDown());
	irmShutdown();
	clockResume();   // IR 跟系統計時器共用 Timer1，irmShutdown 會把計時器一起關掉；不重開的話回到選單後長按會失效
}
