/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               shoot_control.c
** @author:             Li WenHao
** @date:               2024-07-17
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-17
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/



/************************************头文件*******************************************/
#include "shoot_control.h"




/************************************宏定义*******************************************/



/***********************************数据声明******************************************/




/***********************************函数声明******************************************/

void shoot_stop_action(StateMachine_t* StateMachine);
uint8_t shoot_stopOver_condition(StateMachine_t* StateMachine);
void shoot_readyFire_action(StateMachine_t* StateMachine);
uint8_t shoot_readyFireEnd_condition(StateMachine_t* StateMachine);
void shoot_readyShoot_action(StateMachine_t* StateMachine);

void shoot_singleBullet_action(StateMachine_t* StateMachine);
uint8_t shoot_singleBulletEnd_condition(StateMachine_t* StateMachine);
uint8_t shoot_singleBulletBlock_condition(StateMachine_t* StateMachine);

void shoot_continueBullet_action(StateMachine_t* StateMachine);
uint8_t shoot_continueBulletBlock_condition(StateMachine_t* StateMachine);

void shoot_done_action(StateMachine_t* StateMachine);
uint8_t shoot_doneEnterAdjust_condition(StateMachine_t* StateMachine);

void shoot_heat_ready(shoot_control_t* shootControl );

float shoot_heat_Control(shoot_control_t* shootControl);
uint8_t  shoot_heatOver_conditon(StateMachine_t* StateMachine);
void shoot_block_action(StateMachine_t* StateMachine);
uint8_t shoot_blockOverAdjust_condition(StateMachine_t* StateMachine);


void shoot_adjust_action(StateMachine_t* StateMachine);
uint8_t shoot_adjustOverReady_conditon(StateMachine_t* StateMachine);


/***********************************全局变量******************************************/



/***********************************函数定义******************************************/

// 只做单纯的控制，不与其他文件耦合

/*******************************用户数据定义************************************/
static const StateTransition_t transition_table[] = {


    // 当前状态          触发事件   附加条件函数指针      下一状态        动作函数
    {SHOOT_STOP, remote_keyQ_clickEvent, &shoot_stopOver_condition, SHOOT_READY_FRIC, &shoot_readyFire_action},        // 跳转
    {SHOOT_STOP, remote_poleUp_clickEvent, &shoot_stopOver_condition, SHOOT_READY_FRIC, &shoot_readyFire_action}, // 跳转
	  {SHOOT_STOP, remote_keyFUNC_clickEvent, &shoot_stopOver_condition, SHOOT_READY_FRIC, &shoot_readyFire_action}, // 跳转	
	  {SHOOT_STOP, remote_keyGame_startEvent, &shoot_stopOver_condition, SHOOT_READY_FRIC, &shoot_readyFire_action},
    {SHOOT_STOP, defaultEvent, NULL, SHOOT_STOP, &shoot_stop_action},                        // 留守

    {SHOOT_READY_FRIC, remote_keyQ_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转
    {SHOOT_READY_FRIC, remote_poleUp_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action}, // 跳转
	{SHOOT_READY_FRIC, remote_keyFUNC_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action}, // 跳转
    {SHOOT_READY_FRIC, defaultEvent, &shoot_readyFireEnd_condition, SHOOT_READY_SHOOT,
     &shoot_readyShoot_action},                                                        // 跳转
    {SHOOT_READY_FRIC, defaultEvent, NULL, SHOOT_READY_FRIC, &shoot_readyFire_action}, // 留守

    {SHOOT_READY_SHOOT, remote_poleDown_clickEvent, NULL, SHOOT_SINGLE_BULLET, &shoot_singleBullet_action}, // 跳转
    {SHOOT_READY_SHOOT, remote_keyREV_clickEvent, NULL, SHOOT_SINGLE_BULLET,
     &shoot_singleBullet_action},	// 跳转
	{SHOOT_READY_SHOOT, pc_fire_singleShoot_FU_event, NULL, SHOOT_SINGLE_BULLET, &shoot_singleBullet_action},       // 跳转
    {SHOOT_READY_SHOOT, pc_fire_singleShoot_event, NULL, SHOOT_SINGLE_BULLET, &shoot_singleBullet_action},       // 跳转
    {SHOOT_READY_SHOOT, pc_remote_mouseLeft_clickEvent, NULL, SHOOT_SINGLE_BULLET, &shoot_singleBullet_action}, // 跳转

    {SHOOT_READY_SHOOT, remote_keyREV_longPressEvent, NULL, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, // 跳转
    {SHOOT_READY_SHOOT, remote_poleDown_longPressEvent, NULL, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, 
		// 跳转
    {SHOOT_READY_SHOOT, remote_mouseLeft_clickEvent, NULL, SHOOT_SINGLE_BULLET, &shoot_singleBullet_action},    // 跳转
	{SHOOT_READY_SHOOT, remote_mouseLeft_pressEvent, NULL, SHOOT_CONTINUE_BULLET, &shoot_continueBullet_action},
    {SHOOT_READY_SHOOT, pc_remote_mouseLeft_pressEvent, NULL, SHOOT_CONTINUE_BULLET, &shoot_continueBullet_action}, // 跳转
    {SHOOT_READY_SHOOT, pc_fire_countinueShoot_event, NULL, SHOOT_CONTINUE_BULLET, &shoot_continueBullet_action}, // 跳转
   
    {SHOOT_READY_SHOOT, remote_keyQ_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},  // 跳转
    {SHOOT_READY_SHOOT, remote_poleUp_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},         // 跳转
   	{SHOOT_READY_SHOOT, remote_keyFUNC_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},         // 跳转
    {SHOOT_READY_SHOOT, defaultEvent, NULL, SHOOT_READY_SHOOT, &shoot_readyShoot_action}, // 留守
    
		 
    {SHOOT_SINGLE_BULLET, remote_poleUp_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action}, // 跳转
    {SHOOT_SINGLE_BULLET, remote_keyQ_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转
    {SHOOT_SINGLE_BULLET, remote_keyFUNC_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转

    {SHOOT_SINGLE_BULLET, defaultEvent, &shoot_singleBulletEnd_condition, SHOOT_DONE, &shoot_done_action}, // 跳转
	
	//	{SHOOT_SINGLE_BULLET, defaultEvent, &shoot_singleBulletBlock_condition, SHOOT_BLOCK, &shoot_block_action}, // 跳转
	{SHOOT_SINGLE_BULLET, defaultEvent, &shoot_singleBulletBlock_condition, SHOOT_DONE, &shoot_done_action}, // 跳转
    {SHOOT_SINGLE_BULLET, defaultEvent, NULL, SHOOT_SINGLE_BULLET, &shoot_singleBullet_action},            // 留守

		
    {SHOOT_CONTINUE_BULLET, remote_poleUp_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action}, // 跳转
    {SHOOT_CONTINUE_BULLET, remote_keyQ_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转
    {SHOOT_CONTINUE_BULLET, remote_keyFUNC_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转
	{SHOOT_CONTINUE_BULLET, defaultEvent, &shoot_continueBulletBlock_condition, SHOOT_BLOCK,
    &shoot_block_action}, // 跳转
	 
    {SHOOT_CONTINUE_BULLET, pc_fire_countinueShoot_event, &shoot_heatOver_conditon, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, // 留守
    {SHOOT_CONTINUE_BULLET, pc_remote_mouseLeft_pressEvent, &shoot_heatOver_conditon, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, // 留守
    {SHOOT_CONTINUE_BULLET, remote_keyREV_longPressEvent, &shoot_heatOver_conditon, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, // 留守
    {SHOOT_CONTINUE_BULLET, remote_poleDown_longPressEvent, &shoot_heatOver_conditon, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, // 留守    
  	{SHOOT_CONTINUE_BULLET, remote_mouseLeft_pressEvent, &shoot_heatOver_conditon, SHOOT_CONTINUE_BULLET,
     &shoot_continueBullet_action}, // 留守

    {SHOOT_CONTINUE_BULLET, defaultEvent, NULL, SHOOT_DONE, &shoot_done_action}, // 跳转
		
	{SHOOT_DONE, defaultEvent,&shoot_doneEnterAdjust_condition , SHOOT_ADJUST, &shoot_adjust_action}, // 跳转
    {SHOOT_DONE, defaultEvent, NULL, SHOOT_READY_SHOOT, &shoot_readyShoot_action}, // 跳转

	 {SHOOT_BLOCK, remote_poleUp_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action}, // 跳转
   {SHOOT_BLOCK, remote_keyQ_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转
   {SHOOT_BLOCK, remote_keyFUNC_clickEvent, NULL, SHOOT_STOP, &shoot_stop_action},        // 跳转

	 {SHOOT_BLOCK, defaultEvent, &shoot_blockOverAdjust_condition ,SHOOT_ADJUST, &shoot_adjust_action},
	 {SHOOT_BLOCK, defaultEvent, NULL ,SHOOT_BLOCK, &shoot_block_action},
	 
	 {SHOOT_ADJUST, defaultEvent, &shoot_adjustOverReady_conditon ,SHOOT_DONE, &shoot_done_action},
     {SHOOT_ADJUST, defaultEvent, NULL ,SHOOT_ADJUST, &shoot_adjust_action},

};


/***********************************接口赋值************************************/



/*******************************************************************************/

/*
************************************************************************************************************************
*/

void shoot_state_init(StateMachine_t* StateMachine, shoot_control_t* shoot_control) {
    StateMachine->trans_count   = sizeof(transition_table) / sizeof(StateTransition_t);
    StateMachine->current_state = SHOOT_STOP;
    StateMachine->table         = transition_table;
    StateMachine->shoot_control = shoot_control;
}
/**
 * @brief: 射击数据初始化
 *
 */
void shoot_control_init(shoot_control_t* shoot_control) {
    shoot_controlData_t* controlData = &shoot_control->controlData;
    StateMachine_t* StateMachine     = &controlData->StateMachine;
		
    PID_Init(&controlData->motorFricSpeedPID[0], FRIC_SPEED_PID_MAX_OUT, FRIC_SPEED_PID_MAX_IOUT, 0.0f,
             FRIC_SPEED_PID_KP, FRIC_SPEED_PID_KI, FRIC_SPEED_PID_KD, 0.0f, 0.0f, 0.00159154943091895335768883763373f,
             0.0f, 4, 0x11);
    PID_Init(&controlData->motorFricSpeedPID[1], FRIC_SPEED_PID_MAX_OUT, FRIC_SPEED_PID_MAX_IOUT, 0.0f,
             FRIC_SPEED_PID_KP, FRIC_SPEED_PID_KI, FRIC_SPEED_PID_KD, 0.0f, 0.0f, 0.00159154943091895335768883763373f,
             0.0f, 4, 0x11);
    PID_Init(&controlData->motorTriggerAnglePID_SIGN, TRIGGER_ANGLE_PID_MAX_OUT_SIGN, TRIGGER_ANGLE_PID_MAX_IOUT_SIGN, 0.0f,
             TRIGGER_ANGLE_PID_KP_SIGN, TRIGGER_ANGLE_PID_KI_SIGN, TRIGGER_ANGLE_PID_KD_SIGN, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
    PID_Init(&controlData->motorTriggerSpeedPID_SIGN, TRIGGER_SPEED_PID_MAX_OUT_SIGN, TRIGGER_SPEED_PID_MAX_IOUT_SIGN, 0.0f,
             TRIGGER_SPEED_PID_KP_SIGN, TRIGGER_SPEED_PID_KI_SIGN, TRIGGER_SPEED_PID_KD_SIGN, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
	PID_Init(&controlData->motorTriggerAnglePID_FU, TRIGGER_ANGLE_PID_MAX_OUT_FU, TRIGGER_ANGLE_PID_MAX_IOUT_FU, 0.0f,
             TRIGGER_ANGLE_PID_KP_FU, TRIGGER_ANGLE_PID_KI_FU, TRIGGER_ANGLE_PID_KD_FU, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
	PID_Init(&controlData->motorTriggerSpeedPID_FU, TRIGGER_SPEED_PID_MAX_OUT_FU, TRIGGER_SPEED_PID_MAX_IOUT_FU, 0.0f,
             TRIGGER_SPEED_PID_KP_FU, TRIGGER_SPEED_PID_KI_FU, TRIGGER_SPEED_PID_KD_FU, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
	PID_Init(&controlData->motorTriggerAnglePID_CON, TRIGGER_ANGLE_PID_MAX_OUT_CON, TRIGGER_ANGLE_PID_MAX_IOUT_CON, 0.0f,
             TRIGGER_ANGLE_PID_KP_CON, TRIGGER_ANGLE_PID_KI_CON, TRIGGER_ANGLE_PID_KD_CON, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
	PID_Init(&controlData->motorTriggerSpeedPID_CON, TRIGGER_SPEED_PID_MAX_OUT_CON, TRIGGER_SPEED_PID_MAX_IOUT_CON, 0.0f,
             TRIGGER_SPEED_PID_KP_CON, TRIGGER_SPEED_PID_KI_CON, TRIGGER_SPEED_PID_KD_CON, 0.0f, 0.0f,
             0.00159154943091895335768883763373f, 0.0f, 4, 0x11);
	controlData->TriggerAnglePID = &controlData->motorTriggerAnglePID_SIGN;
	controlData->TriggerSpeedPID = &controlData->motorTriggerSpeedPID_SIGN;
   shoot_state_init(StateMachine, shoot_control);
	shoot_control->controlData.adjustControl.adjustTriggetCurrent = ADJUSTTRIGGETCURRENT;
	shoot_control->controlData.functionFlag.SingleBulletDelay = 50;
}

/*
************************************************************************************************************************
*/

/*
************************************************************************************************************************
*/


/**
 *@brief 射击停止动作
 *
 */
void shoot_stop_action(StateMachine_t* StateMachine) {
    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;

    motorData->TriggerTargetSpeed = 0.0f;
    motorData->TriggerTargetAngle = motorData->TriggerRealAngle;

    motorData->TriggerOutCurrent = 0.0f;

    motorData->FireTargetSpeed = 0.0f;

    PID_Clear(controlData->TriggerAnglePID);
    PID_Clear(controlData->TriggerSpeedPID);
}

uint8_t shoot_stopOver_condition(StateMachine_t* StateMachine)
{
	float stopOverFlag = 0;
	    shoot_control_t* shootControl      = (shoot_control_t*)StateMachine->shoot_control;
	if(shootControl->shootMode != zoreForceMode)
		{
			stopOverFlag = 1;
		}
		return stopOverFlag;
}

/*
************************************************************************************************************************
*/

/**
 *@brief 准备射击动作
 *
 * @param motorFireTargetSpeed
 */

void shoot_readyFire_action(StateMachine_t* StateMachine) {
    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;

			motorData->FireTargetSpeed = SHOOT_FIRE_SPEED;
		
}

uint8_t shoot_readyFireEnd_condition(StateMachine_t* StateMachine) {
    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;

    float conditionFlag = 0;
    if (fabs(motorData->FireRealSpeed[0] - motorData->FireTargetSpeed) < 1.0f &&
        fabs(-motorData->FireRealSpeed[1] - motorData->FireTargetSpeed) < 1.0f) {

					conditionFlag = 1;
					
    }
    return conditionFlag;
}

/*
************************************************************************************************************************
*/

/**
 * @brief 射击准备完成
 *
 */
void shoot_readyShoot_action(StateMachine_t* StateMachine) {
    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;
    shootControl->controlData.adjustControl.adjust_enter_event = shoot_no_event;
	
    motorData->TriggerTargetSpeed = PID_Calculate_Angle(controlData->TriggerAnglePID, motorData->TriggerRealAngle,
                                                        motorData->TriggerTargetAngle);
   
  	motorData->TriggerOutCurrent = 
		PID_Calculate(controlData->TriggerSpeedPID, motorData->TriggerRealSpeed, motorData->TriggerTargetSpeed);
		shoot_heat_ready(shootControl);
}

/*
************************************************************************************************************************
*/

/**
 *@brief 单发操作
 *
 */

void shoot_singleBullet_action(StateMachine_t* StateMachine) 
{
    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;
		shoot_refereeData_interface_t *refereeData = &shootControl->refereeData_interface;
		functionFlag_t *functionFlag = &controlData->functionFlag;
	  
	    float BulletAngle = PI_FOUR;
		float BulletHeat = 10 ;
		
		if(StateMachine->last_current_state != StateMachine->current_state){
			controlData ->adjustControl.adjust_enter_event = StateMachine->event;
			PID_Clear(controlData->TriggerAnglePID);
			PID_Clear(controlData->TriggerSpeedPID);
			if(StateMachine->event == pc_fire_singleShoot_FU_event){
				controlData->TriggerAnglePID = &controlData->motorTriggerAnglePID_FU;
				controlData->TriggerSpeedPID = &controlData->motorTriggerSpeedPID_FU;
			}else {
				controlData->TriggerAnglePID = &controlData->motorTriggerAnglePID_SIGN;
				controlData->TriggerSpeedPID = &controlData->motorTriggerSpeedPID_SIGN;
			}
		}
		if(StateMachine->event == pc_fire_singleShoot_event){
			BulletAngle = PI_FOUR ;
		    BulletHeat = 10;
		}

    // 发射一发子弹（1/4PI）
    if (0 == functionFlag->singleBulletFlag && (refereeData->shootHeatLimit - refereeData->shootHeat) > (20+BulletHeat)) {
        motorData->TriggerTargetAngle = rad_format(motorData->TriggerTargetAngle + BulletAngle);
		
			functionFlag->singleBulletTime = xTaskGetTickCount();
        functionFlag->singleBulletFlag        = 1;
		
    }
		
    // PID控制
    motorData->TriggerTargetSpeed = PID_Calculate_Angle(controlData->TriggerAnglePID, motorData->TriggerRealAngle,
                                                        motorData->TriggerTargetAngle);

    motorData->TriggerOutCurrent =
      PID_Calculate(controlData->TriggerSpeedPID, motorData->TriggerRealSpeed, motorData->TriggerTargetSpeed);
}

uint8_t shoot_singleBulletEnd_condition(StateMachine_t* StateMachine) 
{
	float singleBulletEndFlag = 0;

  shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
  shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
	shoot_controlData_t* controlData       = &shootControl->controlData;
	functionFlag_t *functionFlag = &controlData->functionFlag;
	static float last_FireRealSpeed = 0;
	static uint8_t SingleBulletTime = 0;
	if (abs(motorData->FricCurrentFdb[0] > 2500)) 
	{
		SingleBulletTime= int16_constrain(xTaskGetTickCount() - functionFlag->singleBulletTime,0,255);
		if(SingleBulletTime > 120){
		SingleBulletTime  = 80;
		}
		//SingleBulletTime = 80;
	}

  if(rad_format( motorData->TriggerRealAngle - motorData->TriggerTargetAngle )> -0.04f ||
	  motorData->FireRealSpeed[0] - last_FireRealSpeed  > 10.0f) 
	{
		functionFlag->singleBulletFlag = 0;
		singleBulletEndFlag = 1;
		functionFlag->SingleBulletDelay = SingleBulletTime;
	}

	 last_FireRealSpeed = motorData->FireRealSpeed[0];	
   return singleBulletEndFlag;
}

float debug_bullet;
uint8_t shoot_singleBulletBlock_condition(StateMachine_t* StateMachine)
{
	float blockFlag = 0;
	shoot_control_t* shootControl     = (shoot_control_t*)StateMachine->shoot_control;
	shoot_controlData_t* controlData  = &shootControl->controlData;
	functionFlag_t *functionFlag = &controlData->functionFlag;
	
	debug_bullet = xTaskGetTickCount() - functionFlag->singleBulletTime;
    // 堵转检查
	 if (xTaskGetTickCount() - functionFlag->singleBulletTime > 200.0f) {
		    functionFlag->singleBulletFlag = 0;//该发弹已错误，清除标志位
		    blockFlag = 1;
	 }
	 	
	return blockFlag;
}

/*
************************************************************************************************************************
*/

/**
 *@brief 连发操作
 *
 */
void shoot_continueBullet_action(StateMachine_t* StateMachine) {
	
    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;
	
		 functionFlag_t *functionFlag = &controlData->functionFlag;
    // 弹速闭环
		if(StateMachine->current_state != StateMachine->last_current_state){
		 functionFlag->continueBulletTime = xTaskGetTickCount();	
			PID_Clear(controlData->TriggerAnglePID);
			PID_Clear(controlData->TriggerSpeedPID);
		 controlData->TriggerAnglePID = &controlData->motorTriggerAnglePID_CON;
		 controlData->TriggerSpeedPID = &controlData->motorTriggerSpeedPID_CON;
	}
    // 热量控制
    motorData->TriggerTargetSpeed = shoot_heat_Control(shootControl);
		
    // PID控制
    motorData->TriggerOutCurrent =
        PID_Calculate(controlData->TriggerSpeedPID, motorData->TriggerRealSpeed, motorData->TriggerTargetSpeed);
}

uint8_t shoot_continueBulletBlock_condition(StateMachine_t* StateMachine)
{
	float blockFlag = 0;
	shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
	shoot_controlData_t* controlData       = &shootControl->controlData;
  functionFlag_t *functionFlag = &controlData->functionFlag;
	static float last_FireRealSpeed = 0;
			 // 堵转检查
	if ( motorData->TriggerRealSpeed  > 0.8f * motorData->TriggerTargetSpeed
		|| fabs(motorData->TriggerRealSpeed)>0.5f ||
	     motorData->FireRealSpeed[0] - last_FireRealSpeed  > 10.0f) {
			//正常
			   functionFlag->continueBulletTime = xTaskGetTickCount();
	 }else{
	  if (xTaskGetTickCount() - functionFlag->continueBulletTime > 500.0f) {
			blockFlag  = 1;
		}
   }
	last_FireRealSpeed = motorData->FireRealSpeed[0];	
	return blockFlag;
}

/*
************************************************************************************************************************
*/

/**
 *@brief 射击完成
 *
 */
void shoot_done_action(StateMachine_t* StateMachine) {

    shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;

    motorData->TriggerTargetSpeed = 0;
    motorData->TriggerTargetAngle = motorData->TriggerRealAngle;
    // PID控制
    motorData->TriggerOutCurrent =
        PID_Calculate(controlData->TriggerSpeedPID, motorData->TriggerRealSpeed, motorData->TriggerTargetSpeed);
}
uint8_t debug_enterAdjust_num = 0;
uint8_t shoot_doneEnterAdjust_condition(StateMachine_t* StateMachine)
{
		float Flag = 0;
	   shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
	  shoot_controlData_t* controlData       = &shootControl->controlData;
		  static uint8_t SingleBulletDelay_last = 50;
//		if(controlData ->adjustControl.adjust_enter_event == remote_keyREV_clickEvent ||
//		(controlData ->adjustControl.adjust_enter_event ==  pc_fire_singleShoot_event &&
//		(fabs(SingleBulletDelay_last -  controlData->functionFlag.SingleBulletDelay) > 25||
//		 controlData->functionFlag.SingleBulletDelay>= 150)))
//		{
//			Flag = 1;
//			debug_enterAdjust_num++;
//		
//		}
		    SingleBulletDelay_last = controlData->functionFlag.SingleBulletDelay;
		return Flag;
}
/*
************************************************************************************************************************
*/

/**
 * @brief 堵弹调整
 *
 */
 void shoot_block_action(StateMachine_t* StateMachine)
{
	  shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;
	 	 adjust_control_t *adjustControl = &controlData->adjustControl; 
     // 反转
	if(StateMachine->current_state != StateMachine->last_current_state){
		 adjustControl->adjustEnterTime = xTaskGetTickCount();
	}
     motorData->TriggerTargetSpeed = -SHOOT_ADJUST_SPEED;
     motorData->TriggerOutCurrent = PID_Calculate(controlData->TriggerSpeedPID,motorData->TriggerRealSpeed, motorData->TriggerTargetSpeed);	
}

uint8_t shoot_blockOverAdjust_condition(StateMachine_t* StateMachine)
{
	 shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
   shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
	 shoot_controlData_t* controlData       = &shootControl->controlData;
		  	 adjust_control_t *adjustControl = &controlData->adjustControl; 
	 float blockEndFlag = 0;
	  
 if (fabs(motorData->TriggerRealSpeed - motorData->TriggerTargetSpeed) < (SHOOT_ADJUST_SPEED - 1)) 
	{
	//反转中
	 adjustControl->adjustEnterTime = xTaskGetTickCount();
	}
	else{
	  //反转结束
		if(xTaskGetTickCount() - adjustControl->adjustEnterTime > 200.0f && fabs(motorData->TriggerRealSpeed)<1.0f){
			motorData->TriggerTargetAngle = motorData->TriggerRealAngle;
			blockEndFlag = 1;
		}
	}
	return blockEndFlag;
}

/*
************************************************************************************************************************
*/

void shoot_adjust_action(StateMachine_t* StateMachine)
{
		 shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
     shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
		 shoot_controlData_t* controlData       = &shootControl->controlData;
   	 adjust_control_t *adjustControl =        &controlData->adjustControl; 
	
		motorData->TriggerOutCurrent = adjustControl->adjustTriggetCurrent;
	  //motorData->TriggerOutCurrent = 600;
}

uint8_t shoot_adjustOverReady_conditon(StateMachine_t* StateMachine)
{
		 shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
     shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
		 shoot_controlData_t* controlData       = &shootControl->controlData;
   	   adjust_control_t *adjustControl = &controlData->adjustControl; 
	   float blockOverFlag = 0;
	  static float stareTime = 0;

		if(StateMachine->current_state!= StateMachine->last_current_state){
		   stareTime =   xTaskGetTickCount();
		}
			if(fabs(motorData->TriggerRealSpeed) > 0.1f){
				//调整中
				 adjustControl->adjustOverTime = xTaskGetTickCount();
				if(xTaskGetTickCount() - stareTime > 4000.0f){
						blockOverFlag = 1;
				}
			}else{
				if(xTaskGetTickCount() - adjustControl->adjustOverTime > 200.0f){
					motorData->TriggerTargetAngle = motorData->TriggerRealAngle;
					blockOverFlag = 1;
				}
			}

//		if(blockOverFlag == 1){
//			PID_Clear(controlData->TriggerAnglePID);
//			PID_Clear(controlData->TriggerSpeedPID);
//		}
		return blockOverFlag;
}

/*
************************************************************************************************************************
*/

/*
问题：
        发弹机构弹速控制，弹速随着摩擦轮过热而逐渐增加到超过阈值，
        通过修改摩擦轮转速可以控制弹速，怎么将弹速控制在一个设定值附近？
解决方案：因为摩擦轮过热是个慢变的过程，故对弹速总体情况进行分析，
                                        若弹速总体偏高，则拉低其输出转速，
                                        多弹速总体偏低，则拉高其转速。
*/

/**
 *@brief 发射子弹弹速控制
 *
 */

void shoot_control_bulletSpeed(bulletSpeedControl_t* bulletSpeedControl,float BulletTargetSpeed,float BulletRealSpeed,float* MotorFireTargetSpeed) 
{
    float* BulletRealSpeed_last      = &bulletSpeedControl->bulletRealSpeed_last;
    float* MotorFireTargetSpeed_last = &bulletSpeedControl->motorFireTargetSpeed_last;

    float* BulletSpeed_error     = &bulletSpeedControl->BulletSpeed_error;

		bulletSpeedControl->BulletTargetSpeed = BulletTargetSpeed;
    bulletSpeedControl->BulletRealSpeed      = BulletRealSpeed;
    bulletSpeedControl->MotorFireTargetSpeed = *MotorFireTargetSpeed;

    if (BulletRealSpeed != *BulletRealSpeed_last) // 发射子弹，弹速更新
    {
        // 进行正常弹速进行筛选
        if (BulletRealSpeed > BulletTargetSpeed - 5.0f && BulletRealSpeed < BulletTargetSpeed + 1.5f) 
				{
            /*1.判断弹速总体情况(平均值)*/

            /*2.与目标弹速作差*/
            // 误差为负，则总体弹速偏高，需要减少摩擦轮转速

            *BulletSpeed_error     = BulletTargetSpeed - BulletRealSpeed;
            /*3.对摩擦轮弹速进行处理*/
            // 考虑到当将摩擦轮速度降后，误差将会减少，故需在上一次速度的基础上进行控制
            // 使误差趋近为0的可采用PID控制(P控制保险)
            // 需考虑误差存在滞后性的问题，故可使用实际弹速与目标弹速做比较
            *MotorFireTargetSpeed_last = *MotorFireTargetSpeed;
            if (fabs(*BulletSpeed_error) < 0.3f) {
                // 若趋近目标弹速则不进行处理
                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last;
            }
            else if ((*BulletSpeed_error) < -0.6f) {
                if (*BulletSpeed_error > 0) {
                    *BulletSpeed_error = 0.0f;
                }

                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last + 0.2f * (*BulletSpeed_error);
            }
            else if ((*BulletSpeed_error) < -0.9f) {
                if (*BulletSpeed_error > 0) {
                    *BulletSpeed_error = 0.0f;
                }

                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last + 0.3f * (*BulletSpeed_error);
            } else if ((*BulletSpeed_error) < -1.5f) {
                if (*BulletSpeed_error > 0) {
                    *BulletSpeed_error = 0.0f;
                }

                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last + 0.5f * (*BulletSpeed_error);
            } else if ((*BulletSpeed_error) > 1.0f) {
                if (*BulletSpeed_error < 0) {
                    *BulletSpeed_error = 0.0f;
                }

                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last + 0.1f * (*BulletSpeed_error);
            }
            else {

                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last + 0.05f * (*BulletSpeed_error);
            }
        }
        else {
            // 不正常的弹速或者弹速接近阈值，重新控制
            if (BulletRealSpeed > BulletTargetSpeed - 0.3f) {
                *MotorFireTargetSpeed = *MotorFireTargetSpeed_last - 2.0f;
            }
           
        }
        *BulletRealSpeed_last = BulletRealSpeed;
    }
}
															 

//float shoot_heat_Control(shoot_refereeData_interface_t  *refereeData)
//{
//	float motorTriggerTargetSpeed = 0;
//  float heat = fp32_constrain((60.0f - 0.5f * (refereeData->shootCoolingValue - 20.0f)), 40.0f, 60.0f);

//    if ((refereeData->shootHeatLimit - refereeData->shootHeat) >= heat) {
//        motorTriggerTargetSpeed = SHOOT_HIGH_TRIGGER_SPEED;
//    }
//    else {
//        motorTriggerTargetSpeed = 0;
//    }
//		return motorTriggerTargetSpeed;
//}

void shoot_heat_ready(shoot_control_t* shootControl )
{
     shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
	
		 shoot_controlData_t* controlData       = &shootControl->controlData;
	   heat_control_t   *heatControl = &controlData->heatControl;
		shoot_refereeData_interface_t *refereeData = &shootControl->refereeData_interface;
	
	  heatControl->bulletenNum = (refereeData->shootHeatLimit - refereeData->shootHeat) / 10.0;
		heatControl->TriggetEnterAngle = motorData->TriggerRealAngle;
		heatControl->coolTime = xTaskGetTickCount();
		heatControl->rotateNum = 0;
	  heatControl->lastTriggetAngle = motorData->TriggerRealAngle;
   	heatControl->coolButtetNum = 0;
		heatControl->bulletUsedNum = 0;
}

void shoot_bulletNum_Count(shoot_control_t* shootControl )
{
	   shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
		 shoot_controlData_t* controlData       = &shootControl->controlData;
	   heat_control_t   *heatControl = &controlData->heatControl;
		 shoot_refereeData_interface_t *refereeData = &shootControl->refereeData_interface;
		 
	//2.计算已经发弹数量
	 if(motorData->TriggerRealAngle - heatControl->lastTriggetAngle < - PI){
				heatControl->rotateNum++;
		}
		heatControl->bulletUsedNum = ((2.0f * PI * heatControl->rotateNum +  motorData->TriggerRealAngle)  -	heatControl->TriggetEnterAngle) * 8.0f /2.0f /PI; 
		heatControl->lastTriggetAngle = motorData->TriggerRealAngle;
	//3.计算冷却值增加发弹量
	 if(xTaskGetTickCount() - heatControl->coolTime >105){
		//考虑到裁判系统延时，从100ms给到120ms
			heatControl->coolButtetNum += (refereeData->shootCoolingValue / 10.0f)/10.0f;
			heatControl->coolTime = xTaskGetTickCount();
		}
	 		 	//可发子弹数只取整数，冷却子弹数小数累加
		 if(heatControl->coolButtetNum > 1.0f){
			 //整形 +=float
		   heatControl->bulletenNum += heatControl->coolButtetNum;
			 heatControl->coolButtetNum -- ;
			}
}

float shoot_heat_Control(shoot_control_t* shootControl)
{
	float TriggerTargetSpeed = 0;
	shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
	shoot_controlData_t* controlData       = &shootControl->controlData;
	heat_control_t   *heatControl = &controlData->heatControl;
	shoot_bulletNum_Count(shootControl);
	//弹数计算相较于热量比较，排除了裁判系统的延时，故对弹数计算要求高一些
	if(heatControl->bulletenNum - heatControl->bulletUsedNum > 7.0f ){
		if(shootControl->shootMode == shootEnMode_IMU){
			TriggerTargetSpeed = SHOOT_TRIGGER_SPEED  ;
		}else if(shootControl->shootMode == shootEnMode_PC){
			TriggerTargetSpeed = SHOOT_TRIGGER_SPEED +  4 ;
		}
	}else if(heatControl->bulletenNum - heatControl->bulletUsedNum > 3.0f ){ 
	//	TriggerTargetSpeed = 10.0;
		if(heatControl->heatEndFlag == 0){
			heatControl->heatEndFlag = 1;
			motorData->TriggerTargetAngle = motorData->TriggerRealAngle + PI_FOUR ; 
		}else{
			if(fabs(motorData->TriggerRealAngle - motorData->TriggerTargetAngle) < 0.04f){
			  heatControl->heatEndFlag = 0;
				motorData->TriggerTargetAngle = motorData->TriggerRealAngle - 0.04f;
			}
		}
		TriggerTargetSpeed = float_constrain(PID_Calculate_Angle(&controlData->motorTriggerAnglePID_CON, motorData->TriggerRealAngle,
                                         motorData->TriggerTargetAngle),-TRIGGER_ANGLE_PID_MAX_OUT_CON,SHOOT_TRIGGER_SPEED);
//	TriggerTargetSpeed = SHOOT_TRIGGER_SPEED;
	}else{
		TriggerTargetSpeed = 0;
	}
	
	return TriggerTargetSpeed;
}

uint8_t  shoot_heatOver_conditon(StateMachine_t* StateMachine)
{
	shoot_control_t* shootControl          = (shoot_control_t*)StateMachine->shoot_control;
	shoot_controlData_t* controlData       = &shootControl->controlData;
	heat_control_t   *heatControl = &controlData->heatControl;
	shoot_refereeData_interface_t *refereeData = &shootControl->refereeData_interface;
	float TriggerTargetOver = 0;
	if(StateMachine->last_current_state == SHOOT_READY_SHOOT){
			if(refereeData->shootHeatLimit - refereeData->shootHeat > 30){
				TriggerTargetOver = 1;
			}
	}
	//弹数计算相较于热量比较，排除了裁判系统的延时，故对弹数计算要求高一些
	if(heatControl->bulletenNum - heatControl->bulletUsedNum > 1.0f){
		   TriggerTargetOver = 1;
		   heatControl->heatEndFlag = 0;
	}
	return TriggerTargetOver;
}
	/*状态机*/
void shoot_handleEvent(StateMachine_t* sm, shoot_events_e evt) {
    StateTransition_t* transTable = (StateTransition_t*)sm->table;
    for (int i = 0; i < sm->trans_count; i++) {
        if (transTable[i].cur_state == sm->current_state) {
            if ((transTable[i].event == defaultEvent || transTable[i].event == evt) &&
                (transTable[i].condition == NULL || transTable[i].condition(sm))) {
								sm->last_current_state = sm->current_state;
                sm->current_state = transTable[i].next_state;
								sm->event =  transTable[i].event;
                if (transTable[i].action != NULL) {
                    transTable[i].action(sm);
                }
                break;
            }
        }
    }
}

/**
 * @brief 射击控制
 *
 */
void shoot_control(shoot_control_t* shootControl) {
    shoot_motorData_interface_t* motorData = &shootControl->motorData_interface;
    shoot_controlData_t* controlData       = &shootControl->controlData;

    shoot_refereeData_interface_t* refereeData_interface = &shootControl->refereeData_interface;

    bulletSpeedControl_t* bulletSpeedControl = &controlData->bulletSpeedControl;
    StateMachine_t* sm                       = &controlData->StateMachine;

    shoot_handleEvent(sm, shootControl->event);
	
    if (shootControl->shootMode != zoreForceMode) {
         shoot_control_bulletSpeed(bulletSpeedControl,G_BULLET_SPEED_SET,refereeData_interface->shootBulletRealSpeed,&motorData->FireTargetSpeed);
			
    } else {
		sm->event = shoot_no_event;
        sm->current_state     = SHOOT_STOP;
        motorData->TriggerOutCurrent = 0;
		
       //  PID_Clear(&controlData->motorFricSpeedPID[0]);
       // PID_Clear(&controlData->motorFricSpeedPID[1]);
    }
    motorData->FireOutCurrent[0] =
        PID_Calculate(&controlData->motorFricSpeedPID[0], motorData->FireRealSpeed[0], motorData->FireTargetSpeed);
    motorData->FireOutCurrent[1] =
        PID_Calculate(&controlData->motorFricSpeedPID[1], motorData->FireRealSpeed[1], -motorData->FireTargetSpeed);
	
}
