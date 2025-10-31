/******************************** Copyright (c)
****************************************
**
**
**
**---------------------------------File
*Info-------------------------------------------
** @file:               bsp_referee_driver.c
** @author:             Li WenHao
** @date:               2024-07-10
** @version:            V0.0
** @brief:
**
**-------------------------------------------------------------------------------------
** @modified:
** @version:            V0.0
** @author:             Li WenHao
** @date:               2024-07-10
** @note:
**-------------------------------------------------------------------------------------
** @copyright:
**************************************************************************************/

/************************************头文件*******************************************/
#include "bsp_referee_driver.h"

/************************************宏定义*******************************************/

/***********************************数据声明******************************************/

/***********************************函数声明******************************************/

/***********************************全局变量******************************************/

/***********************************函数定义******************************************/

static referee_RXfifo_t referee_RXfifo;

/*******************************************************************************/
void bsp_referee_driver_fifo_init(void) {
    fifo_s_init(&referee_RXfifo.referee_fifo, referee_RXfifo.referee_fifo_buf,
                REFEREE_FIFO_BUF_LENGTH);
}

int bsp_referee_driver_fifo_put(referee_rx_array_t referee_rxbuffer) {
    if (fifo_s_isfull(&referee_RXfifo.referee_fifo) == 0) {
        fifo_s_puts(&referee_RXfifo.referee_fifo, (char*)referee_rxbuffer,
                    Referee_RX_BUF_NUM);
    }

    return fifo_s_free(&referee_RXfifo.referee_fifo);
}

// 裁判系统数据解包
void bsp_referee_driver_data_solve(uint8_t* frame, referee_RXMessage_t* referee_RXMessage) {
    uint8_t index = 0;
    memcpy(&referee_RXfifo.referee_receive_header, frame,
           sizeof(frame_header_struct_t));
    index += sizeof(frame_header_struct_t);
    memcpy(&referee_RXMessage->cmdID, frame + index, sizeof(uint16_t));
    index += sizeof(uint16_t);

    switch (referee_RXMessage->cmdID) {
        case GAME_STATUS_CMD_ID: {
            memcpy(&referee_RXMessage->game_status, frame + index,
                   sizeof(game_status_t));
            break;
        }

        case GAME_ROBOT_HP_CMD_ID: {
            memcpy(&referee_RXMessage->game_robot_HP, frame + index,
                   sizeof(game_robot_HP_t));
            break;
        }
        case ROBOT_STATE_CMD_ID: {
            referee_RXMessage->Referee_OK = 1;
            memcpy(&referee_RXMessage->robot_status, frame + index,
                   sizeof(robot_status_t));

            break;
        }

        case POWER_HEAT_DATA_CMD_ID: {
            memcpy(&referee_RXMessage->power_heat_data, frame + index,
                   sizeof(power_heat_data_t));
            break;
        }

        case HURT_DATA_CMD_ID: {
            memcpy(&referee_RXMessage->hurt_data, frame + index,
                   sizeof(hurt_data_t));
            break;
        }

        case SHOOT_DATA_CMD_ID: {
            memcpy(&referee_RXMessage->shoot_data, frame + index,
                   sizeof(shoot_data_t));
            break;
        }

        case BULLET_REMAINING_CMD_ID: {
            memcpy(&referee_RXMessage->projectile_allowance, frame + index,
                   sizeof(projectile_allowance_t));
            referee_RXMessage->refereeFriendlyForceBulletRemaining.selfBullet = 
					  referee_RXMessage->projectile_allowance.projectile_allowance_17mm;
					
            break;
        }

        default: {
            break;
        }
    }
}

uint32_t bsp_referee_handler_updateFlag(referee_RXMessage_t* referee_RXMessage) {
    uint32_t updateFlag = 0;
    switch (referee_RXMessage->cmdID) {
        case GAME_STATUS_CMD_ID: {
            updateFlag =  game_status_updateEvent;
            break;
        }
        case BULLET_REMAINING_CMD_ID: {
            updateFlag =  bullet_remaining_updateEvent;
            break;
        }
        case ROBOT_STATE_CMD_ID: {
            updateFlag =  robot_status_updateEvent;
            break;
        }
        case POWER_HEAT_DATA_CMD_ID: {
            updateFlag =  power_heat_data_updateEvent;
            break;
        }
        case HURT_DATA_CMD_ID: {
            updateFlag =  hurt_data_updateEvent;
            break;
        }
        case SHOOT_DATA_CMD_ID: {
            updateFlag = shoot_data_updateEvent;
            break;
        }
				case GAME_ROBOT_HP_CMD_ID: {
				    updateFlag = game_robot_hp_updateEvent;
            break;	
				}
				case MULTI_COMMUNICATION_CMD_ID: {
				    updateFlag =  multi_communication_updateEvent;
            break;	
				}
        default: {
           updateFlag = 0;
            break;
        }
    }
		return updateFlag;
}

uint32_t bsp_referee_driver_unpack_data(referee_RXMessage_t* referee_RXMessage) {
    uint8_t byte         = 0;
    uint8_t sof          = HEADER_SOF;
    unpack_data_t* p_obj = &referee_RXfifo.referee_unpack_obj;
    uint32_t updateFlag = 0;
    while (fifo_s_used(&referee_RXfifo.referee_fifo)) {
        byte = fifo_s_get(&referee_RXfifo.referee_fifo);

        switch (p_obj->unpack_step) {
            case STEP_HEADER_SOF: {
                if (byte == sof) {
                    p_obj->unpack_step                     = STEP_LENGTH_LOW;
                    p_obj->protocol_packet[p_obj->index++] = byte;
                }

                else {
                    p_obj->index = 0;
                }
                break;
            }
            case STEP_LENGTH_LOW: {
                p_obj->data_len                        = byte;
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step                     = STEP_LENGTH_HIGH;
                break;
            }

            case STEP_LENGTH_HIGH: {
                p_obj->data_len |= (byte << 8);
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->data_len <
                    (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN)) {
                    p_obj->unpack_step = STEP_FRAME_SEQ;
                }

                else {
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index       = 0;
                }
                break;
            }
						
            case STEP_FRAME_SEQ: {
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step                     = STEP_HEADER_CRC8;
                break;
            }

            case STEP_HEADER_CRC8: {
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->index == REF_PROTOCOL_HEADER_SIZE) {
                    if (verify_crc8_check_sum(p_obj->protocol_packet,
                                              REF_PROTOCOL_HEADER_SIZE)) {
                        p_obj->unpack_step = STEP_DATA_CRC16;
                    }

                    else {
                        p_obj->unpack_step = STEP_HEADER_SOF;
                        p_obj->index       = 0;
                    }
                }
                break;
            }

            case STEP_DATA_CRC16: {
                if (p_obj->index <
                    (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len)) {
                    p_obj->protocol_packet[p_obj->index++] = byte;
                }

                if (p_obj->index >=
                    (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len)) {
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index       = 0;

                    if (verify_crc16_check_sum(p_obj->protocol_packet,
                                               REF_HEADER_CRC_CMDID_LEN +
                                                   p_obj->data_len)) {
                        bsp_referee_driver_data_solve(p_obj->protocol_packet,
                                                      referee_RXMessage);
												updateFlag |= bsp_referee_handler_updateFlag(referee_RXMessage);														 
																										 
                    }
                }
                break;
            }


            default: {
                p_obj->unpack_step = STEP_HEADER_SOF;
                p_obj->index       = 0;
                break;
            }
        }
    }
		return updateFlag;
}



int8_t bsp_referee_driver_init(void* p_container,

                               int8_t (*pf_usart_init)(void),
                               int8_t (*pf_usart_deinit)(void)) {
    bsp_referee_driver_t* p_refereeDriver = p_container;
    // usart drive

    if (pf_usart_init == NULL || pf_usart_deinit == NULL) {

        return 0;
    }

    p_refereeDriver->usartInterface.pf_init   = pf_usart_init;
    p_refereeDriver->usartInterface.pf_deinit = pf_usart_deinit;

    // DR16 drive function
    p_refereeDriver->pf_init = bsp_referee_driver_init;

    p_refereeDriver->pf_read     = bsp_referee_driver_unpack_data;
    p_refereeDriver->pf_fifo_put = bsp_referee_driver_fifo_put;
    // init
    p_refereeDriver->usartInterface.pf_init();
    bsp_referee_driver_fifo_init();
    return 0;
}
