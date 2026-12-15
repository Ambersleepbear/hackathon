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

#define TURN_SPEED 22             // 原地旋轉速度（四輪原地轉要側滑，15 太小會卡住不動）
#define TURN_KICK 40              // 起轉時先用大一點的力量踢一下，克服靜摩擦
#define TURN_KICK_MS 80
#define MAX_SPEED 22              // 循線最高速度（drivelog 實測：15 太小，四輪車會卡住或原地抖動）
#define MIN_BASE 10               // 循線修正時，兩輪共同往前的速度至少這麼多，避免變成原地扭動不前進
#define PUSH_SPEED 15             // 推瓶蓋時多推一段的速度
#define MIN_LINE_THRESHOLD 25     // 校正後讀值 > 這個 = 看到線
#define BAR_MM 286                // 黑直條長度（0.1 mm），實測 28.6 mm
#define ARM_MM 145                // 十字從中心往外伸的長度（0.1 mm），實測 14.5 mm
#define SENSOR_TO_AXLE_MM 190     // 感測器到輪軸（前後兩組輪子中間）的距離（0.1 mm），實測約 19 mm
#define ARRIVE_MM 160             // 踩到十字前緣後再開多遠（0.1 mm）。理論上 = ARM_MM + SENSOR_TO_AXLE_MM = 33.5 mm，
                                  // 但實測會衝過頭約 18 mm（黑直條是在加速途中量的，速度被低估），所以實際用 16 mm。
                                  // 車身中間停在十字中心「前面」就調小、停在「後面」就調大
#define ARRIVE_DEFAULT_MS 350     // 量不到黑直條時間時的預設值
#define TURN_EXTRA_MS 0           // 轉彎偵測完再多轉多久（ms）；轉完明顯不到 90 度就加一點，例如 30
#define TURN_DEBOUNCE_MS 20       // 轉彎時感測器黑／白要持續這麼久才算數（防抖）
#define LOST_MS 1500              // 直走時三顆都白超過這麼久 = 迷路了，停下來（紅燈），避免原地亂轉或衝出場地
#define TURN_TIMEOUT_MS 4000      // 轉彎超過這麼久還沒對到線就放棄並停下（紅燈）
#define PUSH_EXTRA_MS 600         // 推瓶蓋：到交叉點後再往前推多久，讓瓶蓋到下一個交叉點（要實測）
#define BACKOFF_MS 600            // 推完後倒退多久，回到原本的交叉點（通常跟上面一樣）
#define IR_REPEAT_MS 300          // 等待時每隔多久廣播一次自己的進度
#define WHITE_LEVEL 30            // 校正後讀值 < 這個 = 白
#define GAP_CENTER_LEVEL 75       // 數空隙時：中間感測器 < 這個就算「變淺」（空隙太窄讀不到全白；drivelog 實測空隙上 36~63）
#define SIDE_WHITE_LEVEL 45       // 數空隙時：左右感測器 < 這個算白
#define BAR_MIN_MS 60             // 黑直條要連續黑這麼久才算真的上了直條（直條 28.6 mm，走過去要好幾百 ms）
#define GAP_MIN_MS 15             // 三顆都白要持續多久才算一個空隙（太大會漏數、太小會多數）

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
	if(base < MIN_BASE) base = MIN_BASE;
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
//
// 幾何（實測）：感測器在輪軸前方約 19 mm，左右感測器間距約 11.5 mm；場地的十字往外伸 14.5 mm，接著是 6 mm 白色空隙，再來才是黑直條。
// 輪軸停在交叉點中心原地轉時，「中間」感測器畫的圓（半徑 19 mm）剛好落在那圈白色空隙裡，永遠看不到任何一條路
// （廠商的 grid-course 是連續的實線，所以廠商的轉彎方法在那裡可以用、在我們的場地不行）。
// 左右感測器離輪軸比較遠（約 22 mm），會壓到黑直條的開頭，所以改用「轉向那一側」的感測器數線：
//   右轉看右感測器、左轉看左感測器：等它碰到黑（新的那條路）→ 再等它離開黑 = 轉了大約 80 度（模擬結果 60~80 度），
//   剩下的角度由之後的循線修正（容許約 ±18 度）。180 度 = 右轉兩次。
static void turnTo(uint8_t dir)
{
	uint8_t d = (dir - heading + 4) % 4, quarters, k, phase, side;
	uint32_t t0, since;
	if(d == 0) return;
	quarters = (d == 2) ? 2 : 1;
	side = (d == 3) ? 0 : 2;                                          // 左轉看左感測器，右轉（含 180）看右感測器
	if(d == 3) { motorLeft(-TURN_KICK); motorRight(TURN_KICK); }     // 先踢一下
	else       { motorLeft(TURN_KICK);  motorRight(-TURN_KICK); }
	_delay_ms(TURN_KICK_MS);
	if(d == 3) { motorLeft(-TURN_SPEED); motorRight(TURN_SPEED); }   // 左轉
	else       { motorLeft(TURN_SPEED);  motorRight(-TURN_SPEED); }  // 右轉
	t0 = clockMillis();
	for(k = 0; k < quarters && !aborted; ++ k)
	{
		for(phase = 0; phase < 2 && !aborted; ++ phase)              // phase 0：等碰到黑；phase 1：等離開黑
		{
			ledClear(); ledSet(3, phase ? 0 : 30, phase ? 30 : 0, 30); ledRefresh();   // 除錯：紫 = 等碰到黑、青 = 等離開黑
			since = 0;
			while(!checkAbort())
			{
				readCalibratedSensors();
				if(phase == 0 ? (sensors[side] > 65) : (sensors[side] < WHITE_LEVEL))
				{
					if(since == 0) since = clockMillis();
					if(clockMillis() - since >= TURN_DEBOUNCE_MS) break;
				}
				else since = 0;
				if(clockMillis() - t0 > TURN_TIMEOUT_MS) { aborted = 1; break; }   // 太久：停下來（紅燈）
			}
		}
	}
	_delay_ms(TURN_EXTRA_MS);                                         // 補最後幾度（預設 0，實測再調）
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
	// 狀態：0 等第 1 個空隙 → 1 等黑直條 → 2 等第 2 個空隙 → 3 等下一個十字的前緣
	// 每個狀態都要「持續一段時間」才算數，避免感測器剛好壓在黑白交界時閃一下就被誤判
	//（實測：從交叉點中心出發時感測器就在 6 mm 的白色空隙裡，一開動就碰到黑直條的邊緣，很容易閃）
	uint8_t state = 0, allWhite, isBlack, ok;
	uint32_t okSince = 0, whiteSince = 0, since, barStart = 0, arriveMs = ARRIVE_DEFAULT_MS;

	lastPos = 100;                    // 每段開始都假設線在正中間，不沿用上一段（轉彎前）的記憶
	lastErr = 0;

	// 從交叉點中心出發時，感測器停在 6 mm 的白色空隙裡、離黑直條只剩 1.5 mm，
	// 一開動幾乎馬上就壓到直條，來不及「白 15 ms」→ 第 1 個空隙會漏數，變成多走一格（實測約 5 次 1 次）。
	// 所以出發前先看一眼：已經在白色上，就直接當作第 1 個空隙已經找到
	readCalibratedSensors();
	if(sensors[0] < SIDE_WHITE_LEVEL && sensors[1] < GAP_CENTER_LEVEL && sensors[2] < SIDE_WHITE_LEVEL) state = 1;

	while(!checkAbort())
	{
		readCalibratedSensors();
		followLine();
		pollIR();

		// 空隙只有 6 mm，中間感測器看到的範圍會同時包到兩邊的黑，所以在空隙上常常讀不到全白（drivelog 實測約 55）。
		// 左右兩顆在空隙上是白的；而車子左右晃、中間那顆離開黑線時，總有一邊會壓到黑 → 用「兩側都白」來區分
		allWhite = sensors[0] < SIDE_WHITE_LEVEL && sensors[1] < GAP_CENTER_LEVEL && sensors[2] < SIDE_WHITE_LEVEL;
		isBlack = sensors[1] > 85;                                      // 黑直條上實測 99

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
		ok = (state == 0 || state == 2) ? allWhite : isBlack;
		if(!ok) { okSince = 0; continue; }
		if(okSince == 0) okSince = clockMillis();
		if(clockMillis() - okSince < ((state == 1) ? BAR_MIN_MS : GAP_MIN_MS)) continue;

		if(state == 1) barStart = okSince;                                 // 黑直條從 okSince 開始
		if(state == 2 && barStart)                                         // 第 2 個空隙從 okSince 開始 → 黑直條花了多久
			arriveMs = (okSince - barStart) * ARRIVE_MM / BAR_MM;
		if(state == 3) break;                                              // 踩到下一個十字的前緣
		state ++;
		okSince = 0;
	}
	// 現在中間感測器剛踩到下一個十字的前緣（離交叉點中心 14.5 mm），輪軸還在後面 19 mm。
	// 要讓輪軸停在交叉點中心（轉彎才轉得準），還要再前進 14.5 + 19 = 33.5 mm。
	// 速度用剛剛經過的黑直條（28.6 mm）花了多久來估，這樣電量、輪子卡不卡都會自動跟著調整
	ledClear(); ledSet(4, 0, 30, 0); ledRefresh();  // 除錯：最下面綠燈 = 正在開到交叉點中心
	since = clockMillis();
	while(!aborted && !checkAbort())
	{
		readCalibratedSensors();
		followLine();
		if(clockMillis() - since >= arriveMs) break;
	}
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
		else if(op == OP_DRIVELOG) { driveLog(); }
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
