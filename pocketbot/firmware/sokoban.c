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

#include "irmini/irmini.h"

#include "util/store.h"
#include "util/util.h"

#include <avr/eeprom.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <stdlib.h>

// - - - 可調參數（實際上場地測過再調） - - - //

#define TURN_SPEED 15             // 原地旋轉速度
#define MAX_SPEED 15              // 循線最高速度（廠商 20；慢一點比較不晃、空隙也比較好數）
#define PUSH_SPEED 15             // 推瓶蓋時多推一段的速度
#define MIN_LINE_THRESHOLD 25     // 校正後讀值 > 這個 = 看到線
#define ARRIVE_EXTRA_MS 150       // 感測器到交叉點中心線後，再往前多少 ms 讓輪軸也到中心（太短：轉彎變 180 度；太長：停過頭）
#define TURN_DEBOUNCE_MS 30       // 轉彎數線的防抖：白／黑要持續這麼久才算數（實測一條線的黑約 200 ms 以上）
#define LOST_MS 1500              // 直走時三顆都白超過這麼久 = 迷路了，停下來（紅燈），避免原地亂轉或衝出場地
#define TURN_TIMEOUT_MS 4000      // 轉彎超過這麼久還沒對到線就放棄並停下（紅燈）
#define PUSH_EXTRA_MS 600         // 推瓶蓋：到交叉點後再往前推多久，讓瓶蓋到下一個交叉點（要實測）
#define BACKOFF_MS 600            // 推完後倒退多久，回到原本的交叉點（通常跟上面一樣）
#define IR_REPEAT_MS 300          // 等待時每隔多久廣播一次自己的進度
#define WHITE_LEVEL 30            // 校正後讀值 < 這個 = 白
#define GAP_MIN_MS 10             // 三顆都白要持續多久才算一個空隙（太大會漏數、太小會多數）

#define P_GAIN 0.25f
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
	lastErr = err;
	base = MAX_SPEED - labs(diff);
	left = clamp(base + diff, -MAX_SPEED, MAX_SPEED);
	right = clamp(base - diff, -MAX_SPEED, MAX_SPEED);
	motorLeft(left);
	motorRight(right);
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

// 原地轉到指定方向（N=0 E=1 S=2 W=3，順時針）
// 依 spinlog 實測：原地轉時中間感測器的讀值很乾淨，不是 ~0（白）就是 ~90（黑），一條線約 200~450 ms 的黑，
// 但輪子在紙上會卡，轉速不穩定，所以「盲轉固定時間」不可靠。改成數線，並加防抖：
//   白要連續 TURN_DEBOUNCE_MS 才算離開線，黑要連續 TURN_DEBOUNCE_MS 才算碰到下一條線
// 90 度數 1 條、180 度數 2 條
static void turnTo(uint8_t dir)
{
	uint8_t d = (dir - heading + 4) % 4, lines, k, phase;
	uint32_t t0, since;
	if(d == 0) return;
	lines = (d == 2) ? 2 : 1;
	if(d == 3) { motorLeft(-TURN_SPEED); motorRight(TURN_SPEED); }   // 左轉
	else       { motorLeft(TURN_SPEED);  motorRight(-TURN_SPEED); }  // 右轉（含 180 度）
	t0 = clockMillis();
	for(k = 0; k < lines && !aborted; ++ k)
	{
		for(phase = 0; phase < 2 && !aborted; ++ phase)              // phase 0：等離開線（白）；phase 1：等碰到下一條線（黑）
		{
			ledClear(); ledSet(3, phase ? 0 : 30, phase ? 30 : 0, 30); ledRefresh();   // 除錯：紫 = 等白、青 = 等黑
			since = 0;
			while(!checkAbort())
			{
				readCalibratedSensors();
				if(phase == 0 ? (sensors[1] < WHITE_LEVEL) : (sensors[1] > 75))
				{
					if(since == 0) since = clockMillis();
					if(clockMillis() - since >= TURN_DEBOUNCE_MS) break;
				}
				else since = 0;
				if(clockMillis() - t0 > TURN_TIMEOUT_MS) { aborted = 1; break; }   // 太久：停下來（紅燈）
			}
		}
	}
	stopMotors();
	heading = dir;
}

// 沿線前進到下一個交叉點
// 場地每一段路是：交叉塊 → 白 → 黑直條 → 白 → 下一個交叉塊
// 廠商原本用「三顆都黑」判斷交叉點，但場地邊緣的 T 字塊、角落的 L 字塊外側沒有黑色，
// 外側那顆感測器永遠看不到黑，車子就一路衝出去。所以改成數白色空隙：
// 數到第 2 個空隙之後，中間那顆再看到黑 = 到了下一個交叉點（三顆都黑也算，作為備援）
static void forwardOneNode()
{
	uint8_t gaps = 0, inGap = 0, allWhite;
	uint32_t whiteSince = 0, since;

	lastPos = 100;                    // 每段開始都假設線在正中間，不沿用上一段（轉彎前）的記憶
	lastErr = 0;

	while(!checkAbort())
	{
		readCalibratedSensors();
		followLine();
		pollIR();

		allWhite = sensors[0] < WHITE_LEVEL && sensors[1] < WHITE_LEVEL && sensors[2] < WHITE_LEVEL;

		// 除錯燈號：數到幾個空隙就亮幾顆藍燈；正在白色上時最後一顆亮紅燈
		ledClear();
		if(gaps >= 1) ledSet(0, 0, 0, 40);
		if(gaps >= 2) ledSet(1, 0, 0, 40);
		if(gaps >= 3) ledSet(2, 0, 0, 40);
		if(allWhite) ledSet(4, 40, 0, 0);
		ledRefresh();
		if(allWhite)
		{
			if(!inGap)
			{
				if(whiteSince == 0) whiteSince = clockMillis();
				if(clockMillis() - whiteSince >= GAP_MIN_MS) { gaps ++; inGap = 1; }   // 白夠久才算空隙，避免晃一下就多數
			}
			if(whiteSince && clockMillis() - whiteSince > LOST_MS) { aborted = 1; break; }   // 白太久 = 迷路
		}
		else
		{
			whiteSince = 0;
			inGap = 0;
			if(gaps >= 2 && sensors[1] > 65) break;                                       // 第 2 個空隙後踩到黑
			if(gaps >= 1 && sensors[0] > 65 && sensors[1] > 65 && sensors[2] > 65) break;  // 三顆都黑（中間的十字）
		}
	}
	// 剛踩到交叉塊的「前緣」時，輪軸還在交叉點後面一段距離；這時原地轉，感測器畫的圓碰不到側邊的路，
	// 會一路轉到背後那條路，變成 180 度（spinlog 實測就是這樣）。
	// 所以繼續循線，直到左或右感測器壓到交叉點的橫向那條（= 感測器到了交叉點中心線），再往前 ARRIVE_EXTRA_MS 讓輪軸也到中心
	since = clockMillis();
	while(!aborted && !checkAbort())
	{
		readCalibratedSensors();
		followLine();
		if(sensors[0] > 65 || sensors[2] > 65) break;
		if(clockMillis() - since > 800) break;      // 保險：找不到橫線就不等了
	}
	ledClear(); ledSet(4, 0, 30, 0); ledRefresh();  // 除錯：最下面綠燈 = 已到中心線，正在補最後一段
	_delay_ms(ARRIVE_EXTRA_MS);
	stopMotors();
}

// 推瓶蓋：瓶蓋在前方交叉點上，車子走到那裡時瓶蓋還沒到下一格，所以再多推一段、再退回來
static void pushOneNode()
{
	forwardOneNode();
	if(aborted) return;
	motorLeft(PUSH_SPEED); motorRight(PUSH_SPEED);
	_delay_ms(PUSH_EXTRA_MS);
	motorLeft(-PUSH_SPEED); motorRight(-PUSH_SPEED);
	_delay_ms(BACKOFF_MS);
	stopMotors();
}

// 除錯：原地右轉並記錄感測器讀值到 EEPROM
// 從 SPINLOG_ADDR 開始，每 SPINLOG_DT_MS 記一筆（左、中、右各 1 byte，0~100），共 SPINLOG_N 筆
// 開頭先寫 2 byte 標記 0xA5 0x5A，讀回來時用來確認有記到
#define SPINLOG_ADDR 0x40
#define SPINLOG_N 300
#define SPINLOG_DT_MS 10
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
	eeprom_update_byte((uint8_t*)SPINLOG_ADDR, 0xA5);
	eeprom_update_byte((uint8_t*)(SPINLOG_ADDR + 1), 0x5A);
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

	heading = PLAN_START_HEADING;
	myCheckpoint = 0;
	otherCheckpoint = 0;
	aborted = 0;
	_delay_ms(500);                       // 讓手離開

	for(i = 0; i < PLAN_LEN && !aborted; ++ i)
	{
		op = pgm_read_byte(&PLAN[i][0]);
		arg = pgm_read_byte(&PLAN[i][1]);
		showStep(i, 0, 30, 0);            // 綠燈 = 第幾步（5 顆輪流）
		if(op == OP_MOVE)        { turnTo(arg); forwardOneNode(); }
		else if(op == OP_PUSH)   { turnTo(arg); pushOneNode(); }
		else if(op == OP_SIGNAL) { myCheckpoint = arg; broadcastCheckpoint(); broadcastCheckpoint(); }
		else if(op == OP_WAIT)   { waitFor(arg); }
		else if(op == OP_SPINLOG) { spinLog(); }
	}
	stopMotors();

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
