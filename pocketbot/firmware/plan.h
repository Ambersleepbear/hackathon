// 這個檔案由 make_plan.py 自動產生；不要手改
#pragma once
#include <avr/pgmspace.h>
#include "programs/sokoban.h"

#define PLAN_ROBOT_ID 1
#define PLAN_START_HEADING DIR_E
#define PLAN_LEN 30

static const uint8_t PLAN[PLAN_LEN][2] PROGMEM = {
	{OP_MOVE, DIR_E},
	{OP_PUSH, DIR_S},
	{OP_PUSH, DIR_S},
	{OP_PUSH, DIR_E},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_E},
	{OP_MOVE, DIR_S},
	{OP_PUSH, DIR_S},
	{OP_MOVE, DIR_W},
	{OP_MOVE, DIR_W},
	{OP_MOVE, DIR_W},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_E},
	{OP_MOVE, DIR_E},
	{OP_MOVE, DIR_S},
	{OP_MOVE, DIR_W},
	{OP_MOVE, DIR_E},
	{OP_MOVE, DIR_S},
	{OP_MOVE, DIR_E},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_W},
	{OP_MOVE, DIR_S},
	{OP_MOVE, DIR_S},
	{OP_PUSH, DIR_W},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_N},
	{OP_MOVE, DIR_W},
};
