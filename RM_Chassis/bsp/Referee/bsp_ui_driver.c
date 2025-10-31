/******************************** Copyright (c) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_ui_driver.c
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
#include "bsp_ui_driver.h"
#include "chassis_control.h"

/************************************宏定义*******************************************/

/***********************************数据声明******************************************/
uint16_t GraphNum = 0;
/***********************************函数声明******************************************/

/***********************************全局变量******************************************/

/***********************************函数定义******************************************/

// 先收到才能发送
/*******************************用户数据定义************************************/

/***********************************接口赋值************************************/
static uint8_t seqcount; // 包序号
/*******************************************************************************/

/*==============================================================================
              ##### UI基本图形绘制函数 #####
  ==============================================================================
    [..]  该部分提供如下函数:
          (+) 绘制直线 Draw_Line
      (+) 绘制矩形 Draw_Rectangle
      (+) 绘制整圆 Draw_Circle
      (+) 绘制椭圆 Draw_Ellipse
      (+) 绘制圆弧 Draw_Arc
      (+) 绘制小数 Draw_Float
      (+) 绘制整数 Draw_Int
      (+) 绘制字符 Draw_String
*/

/**
 *@brief 绘制直线
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param Width
 * @param StartX
 * @param StartY
 * @param EndX
 * @param EndY
 */
void bsp_ui_driver_drawLine(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                            char GraphName[3],            // 图形名 作为客户端的索引
                            uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                            uint8_t Layer,                // UI图形图层 [0,9]
                            uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                            uint16_t Width,               // 线宽
                            uint16_t StartX,              // 起始坐标X
                            uint16_t StartY,              // 起始坐标Y
                            uint16_t EndX,                // 截止坐标X
                            uint16_t EndY)                // 截止坐标Y
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Line;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->width           = Width;
    Graph->start_x         = StartX;
    Graph->start_y         = StartY;
    Graph->end_x           = EndX;
    Graph->end_y           = EndY;
}


/**
 *@brief 绘制矩形
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param Width
 * @param StartX
 * @param StartY
 * @param EndX
 * @param EndY
 */
void bsp_ui_driver_drawRectangle(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                                 char GraphName[3],            // 图形名 作为客户端的索引
                                 uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                                 uint8_t Layer,                // UI图形图层 [0,9]
                                 uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                                 uint16_t Width,               // 线宽
                                 uint16_t StartX,              // 起始坐标X
                                 uint16_t StartY,              // 起始坐标Y
                                 uint16_t EndX,                // 截止坐标X
                                 uint16_t EndY)                // 截止坐标Y
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Rectangle;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->width           = Width;
    Graph->start_x         = StartX;
    Graph->start_y         = StartY;
    Graph->end_x           = EndX;
    Graph->end_y           = EndY;
}


/**
 *@brief 绘制整圆
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param Width
 * @param CenterX
 * @param CenterY
 * @param Radius
 */
void bsp_ui_driver_drawCircle(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                              char GraphName[3],            // 图形名 作为客户端的索引
                              uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                              uint8_t Layer,                // UI图形图层 [0,9]
                              uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                              uint16_t Width,               // 线宽
                              uint16_t CenterX,             // 圆心坐标X
                              uint16_t CenterY,             // 圆心坐标Y
                              uint16_t Radius)              // 半径
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Circle;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->width           = Width;
    Graph->start_x         = CenterX;
    Graph->start_y         = CenterY;
    Graph->radius          = Radius;
}


/**
 *@brief 绘制椭圆
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param Width
 * @param CenterX
 * @param CenterY
 * @param XHalfAxis
 * @param YHalfAxis
 */
void bsp_ui_driver_drawEllipse(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                               char GraphName[3],            // 图形名 作为客户端的索引
                               uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                               uint8_t Layer,                // UI图形图层 [0,9]
                               uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                               uint16_t Width,               // 线宽
                               uint16_t CenterX,             // 圆心坐标X
                               uint16_t CenterY,             // 圆心坐标Y
                               uint16_t XHalfAxis,           // X半轴长
                               uint16_t YHalfAxis)           // Y半轴长
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Ellipse;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->width           = Width;
    Graph->start_x         = CenterX;
    Graph->start_y         = CenterY;
    Graph->end_x           = XHalfAxis;
    Graph->end_y           = YHalfAxis;
}


/**
 *@brief 绘制圆弧
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param StartAngle
 * @param EndAngle
 * @param Width
 * @param CenterX
 * @param CenterY
 * @param XHalfAxis
 * @param YHalfAxis
 */
void bsp_ui_driver_drawArc(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                           char GraphName[3],            // 图形名 作为客户端的索引
                           uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                           uint8_t Layer,                // UI图形图层 [0,9]
                           uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                           uint16_t StartAngle,          // 起始角度 [0,360]
                           uint16_t EndAngle,            // 截止角度 [0,360]
                           uint16_t Width,               // 线宽
                           uint16_t CenterX,             // 圆心坐标X
                           uint16_t CenterY,             // 圆心坐标Y
                           uint16_t XHalfAxis,           // X半轴长
                           uint16_t YHalfAxis)           // Y半轴长
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Arc;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->start_angle     = StartAngle;
    Graph->end_angle       = EndAngle;
    Graph->width           = Width;
    Graph->start_x         = CenterX;
    Graph->start_y         = CenterY;
    Graph->end_x           = XHalfAxis;
    Graph->end_y           = YHalfAxis;
}


/**
 *@brief 绘制小数
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param NumberSize
 * @param Significant
 * @param Width
 * @param StartX
 * @param StartY
 * @param FloatData
 */
void bsp_ui_driver_drawFloat(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                             char GraphName[3],            // 图形名 作为客户端的索引
                             uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                             uint8_t Layer,                // UI图形图层 [0,9]
                             uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                             uint16_t NumberSize,          // 字体大小
                             uint16_t Significant,         // 有效位数
                             uint16_t Width,               // 线宽
                             uint16_t StartX,              // 起始坐标X
                             uint16_t StartY,              // 起始坐标Y
                             float FloatData)              // 数字内容
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Float;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->start_angle     = NumberSize;
    Graph->end_angle       = Significant;
    Graph->width           = Width;
    Graph->start_x         = StartX;
    Graph->start_y         = StartY;
    int32_t IntData        = FloatData * 1000;
    Graph->radius          = (IntData & 0x000003ff) >> 0;
    Graph->end_x           = (IntData & 0x001ffc00) >> 10;
    Graph->end_y           = (IntData & 0xffe00000) >> 21;
}


/**
 *@brief 绘制整数
 *
 * @param Graph
 * @param GraphName
 * @param GraphOperate
 * @param Layer
 * @param Color
 * @param NumberSize
 * @param Width
 * @param StartX
 * @param StartY
 * @param IntData
 */
void bsp_ui_driver_drawInt(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                           char GraphName[3],            // 图形名 作为客户端的索引
                           uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                           uint8_t Layer,                // UI图形图层 [0,9]
                           uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                           uint16_t NumberSize,          // 字体大小
                           uint16_t Width,               // 线宽
                           uint16_t StartX,              // 起始坐标X
                           uint16_t StartY,              // 起始坐标Y
                           int32_t IntData)              // 数字内容
{
    GraphNum               = (GraphOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    Graph->graphic_name[0] = GraphName[0];
    Graph->graphic_name[1] = GraphName[1];
    Graph->graphic_name[2] = GraphName[2];
    Graph->operate_tpye    = GraphOperate;
    Graph->graphic_tpye    = UI_Graph_Int;
    Graph->layer           = Layer;
    Graph->color           = Color;
    Graph->start_angle     = NumberSize;
    Graph->width           = Width;
    Graph->start_x         = StartX;
    Graph->start_y         = StartY;
    Graph->radius          = (IntData & 0x000003ff) >> 0;
    Graph->end_x           = (IntData & 0x001ffc00) >> 10;
    Graph->end_y           = (IntData & 0xffe00000) >> 21;
}


/**
 *@brief 绘制字符
 *
 * @param String
 * @param Client_character
 * @param StringName
 * @param StringOperate
 * @param Layer
 * @param Color
 * @param CharSize
 * @param StringLength
 * @param Width
 * @param StartX
 * @param StartY
 * @param data
 */
void bsp_ui_driver_drawString(graphic_data_struct_t* String,                   // UI图形数据结构体指针
                              ext_client_custom_character_t* Client_character, // 字符数据存放结构体
                              char StringName[3],                              // 图形名 作为客户端的索引
                              uint8_t StringOperate,                           // UI图形操作 对应UI_Graph_XXX的4种操作
                              uint8_t Layer,                                   // UI图形图层 [0,9]
                              uint8_t Color,                                   // UI图形颜色 对应UI_Color_XXX的9种颜色
                              uint16_t CharSize,                               // 字体大小
                              uint16_t StringLength,                           // 字符串长度
                              uint16_t Width,                                  // 线宽
                              uint16_t StartX,                                 // 起始坐标X
                              uint16_t StartY,                                 // 起始坐标Y
                              char data[])                                     // 发送的数据

{
    GraphNum                = (StringOperate != UI_Graph_Add) ? GraphNum : GraphNum + 1;
    String->graphic_name[0] = StringName[0];
    String->graphic_name[1] = StringName[1];
    String->graphic_name[2] = StringName[2];
    String->operate_tpye    = StringOperate;
    String->graphic_tpye    = UI_Graph_String;
    String->layer           = Layer;
    String->color           = Color;
    String->start_angle     = CharSize;
    String->end_angle       = StringLength;
    String->width           = Width;
    String->start_x         = StartX;
    String->start_y         = StartY;

    String->radius = 0;
    String->end_x  = 0;
    String->end_y  = 0;

    for (uint8_t i = 0; i < strlen(data); i++) {
        Client_character->data[i] = data[i];
    }

    for (uint8_t i = strlen(data); i < 20; i++) {
        Client_character->data[i] = 0;
    }
}

// 删除图层
void bsp_ui_driver_deleteLay(ext_client_custom_graphic_delete_t* graphic_delete, uint8_t lay) {
    graphic_delete->operate_tpye = 1;
    graphic_delete->layer        = lay;
}
// 删除图层
void bsp_ui_driver_deleteAll(ext_client_custom_graphic_delete_t* graphic_delete) { graphic_delete->operate_tpye = 2; }
void bsp_ui_driver_multiRobot_bulletRemain(multiRobot_data_t* multiRobot_data, uint8_t receiver_robotID,
                                           uint16_t bulletRemain) {
    multiRobot_data->Interactive_header_data.data_cmd_id = 0x203;
    multiRobot_data->Interactive_header_data.receiver_ID = receiver_robotID;
    multiRobot_data->bullet_remain                       = bulletRemain;
}
void bsp_ui_driver_Send(void* p_container, ui_TXMessage_t* ui_TXMessage, uint8_t robot_id, uint16_t drawID) {
    bsp_ui_driver_t* p_uiDriver = p_container;
    ui_tx_array_t uiTxBuffer;
    switch (drawID) {
        case UI_DataID_Delete: {
            ui_TXMessage->graphic_dele.FrameHead.sof                       = 0xA5;
            ui_TXMessage->graphic_dele.FrameHead.dataLenth                 = 8;
            ui_TXMessage->graphic_dele.FrameHead.seq                       = (seqcount++) & 0xFF;
            ui_TXMessage->graphic_dele.CmdId                               = 0x0301;
            ui_TXMessage->graphic_dele.Interactive_header_data.data_cmd_id = UI_DataID_Delete;
            ui_TXMessage->graphic_dele.Interactive_header_data.sender_ID   = robot_id;
            ui_TXMessage->graphic_dele.Interactive_header_data.receiver_ID = 0x0100 + robot_id;
            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->graphic_dele.FrameHead.sof,
                                                      sizeof(ui_TXMessage->graphic_dele.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->graphic_dele.FrameHead.sof, GRAPHIC_DELETE_LEN);

            memcpy(&uiTxBuffer, &ui_TXMessage->graphic_dele, GRAPHIC_DELETE_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, GRAPHIC_DELETE_LEN);
            break;
        }
        case UI_DataID_Draw1: {
            ui_TXMessage->graphic_single.FrameHead.sof                       = 0xA5;
            ui_TXMessage->graphic_single.FrameHead.seq                       = (seqcount++) & 0xFF;
            ui_TXMessage->graphic_single.CmdId                               = 0x0301;
            ui_TXMessage->graphic_single.Interactive_header_data.sender_ID   = robot_id;
            ui_TXMessage->graphic_single.Interactive_header_data.receiver_ID = 0x0100 + robot_id;
            ui_TXMessage->graphic_single.FrameHead.dataLenth                 = 21;
            ui_TXMessage->graphic_single.Interactive_header_data.data_cmd_id = UI_DataID_Draw1;
            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->graphic_single.FrameHead.sof,
                                                      sizeof(ui_TXMessage->graphic_single.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->graphic_single.FrameHead.sof, GRAPHIC_SINGLE_LEN);
            memcpy(&uiTxBuffer, &ui_TXMessage->graphic_single, GRAPHIC_SINGLE_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, GRAPHIC_SINGLE_LEN);
            break;
        }
        case UI_DataID_Draw2: {
            ui_TXMessage->graphic_two.FrameHead.sof                       = 0xA5;
            ui_TXMessage->graphic_two.FrameHead.seq                       = (seqcount++) & 0xFF;
            ui_TXMessage->graphic_two.CmdId                               = 0x0301;
            ui_TXMessage->graphic_two.Interactive_header_data.sender_ID   = robot_id;
            ui_TXMessage->graphic_two.Interactive_header_data.receiver_ID = 0x0100 + robot_id;
            ui_TXMessage->graphic_two.FrameHead.dataLenth                 = 36;
            ui_TXMessage->graphic_two.Interactive_header_data.data_cmd_id = UI_DataID_Draw2;
            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->graphic_two.FrameHead.sof,
                                                      sizeof(ui_TXMessage->graphic_two.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->graphic_two.FrameHead.sof, GRAPHIC_TWO_LEN);
            memcpy(&uiTxBuffer, &ui_TXMessage->graphic_two, GRAPHIC_TWO_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, GRAPHIC_TWO_LEN);
            break;
        }
        case UI_DataID_Draw5: {

            ui_TXMessage->graphic_five.FrameHead.sof                       = 0xA5;
            ui_TXMessage->graphic_five.FrameHead.seq                       = (seqcount++) & 0xFF;
            ui_TXMessage->graphic_five.CmdId                               = 0x0301;
            ui_TXMessage->graphic_five.Interactive_header_data.sender_ID   = robot_id;
            ui_TXMessage->graphic_five.Interactive_header_data.receiver_ID = 0x0100 + robot_id;
            ui_TXMessage->graphic_five.FrameHead.dataLenth                 = 81;
            ui_TXMessage->graphic_five.Interactive_header_data.data_cmd_id = UI_DataID_Draw5;
            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->graphic_five.FrameHead.sof,
                                                      sizeof(ui_TXMessage->graphic_five.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->graphic_five.FrameHead.sof, GRAPHIC_FIVE_LEN);
            memcpy(&uiTxBuffer, &ui_TXMessage->graphic_five, GRAPHIC_FIVE_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, GRAPHIC_FIVE_LEN);

            break;
        }
        case UI_DataID_Draw7: {

            ui_TXMessage->graphic_seven.FrameHead.sof                       = 0xA5;
            ui_TXMessage->graphic_seven.FrameHead.seq                       = (seqcount++) & 0xFF;
            ui_TXMessage->graphic_seven.CmdId                               = 0x0301;
            ui_TXMessage->graphic_seven.Interactive_header_data.sender_ID   = robot_id;
            ui_TXMessage->graphic_seven.Interactive_header_data.receiver_ID = 0x0100 + robot_id;
            ui_TXMessage->graphic_seven.FrameHead.dataLenth                 = 111;
            ui_TXMessage->graphic_seven.Interactive_header_data.data_cmd_id = UI_DataID_Draw7;
            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->graphic_seven.FrameHead.sof,
                                                      sizeof(ui_TXMessage->graphic_seven.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->graphic_seven.FrameHead.sof, GRAPHIC_SENCE_LEN);
            memcpy(&uiTxBuffer, &ui_TXMessage->graphic_seven, GRAPHIC_SENCE_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, GRAPHIC_SENCE_LEN);
            break;
        }
        case UI_DataID_DrawChar: {

            ui_TXMessage->character.FrameHead.sof = 0xA5;
            ui_TXMessage->character.FrameHead.seq = (seqcount++) & 0xFF;

            ui_TXMessage->character.CmdId                               = 0x0301;
            ui_TXMessage->character.Interactive_header_data.sender_ID   = robot_id;
            ui_TXMessage->character.Interactive_header_data.receiver_ID = 0x0100 + robot_id;
            ui_TXMessage->character.FrameHead.dataLenth                 = 51;
            ui_TXMessage->character.Interactive_header_data.data_cmd_id = UI_DataID_DrawChar;
            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->character.FrameHead.sof,
                                                      sizeof(ui_TXMessage->character.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->character.FrameHead.sof, CHARACTER_LEN);

            memcpy(&uiTxBuffer, &ui_TXMessage->character, CHARACTER_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, CHARACTER_LEN);
            break;
        }
        case UI_DataID_Robot: {

            /*
            需要编辑的信息：
            交互数据：	命令id:对应的0x20x，用来区分发送者
                                    接受者ID：根据红蓝方不同要记录不同ID，可以用自身ID进行加减
                                    发送者ID：
            数据体：	无符号16位整型，用来传递弹丸数量
            */
            ui_TXMessage->multiRobot_data.FrameHead.sof                       = 0xA5;
            ui_TXMessage->multiRobot_data.FrameHead.seq                       = (seqcount++) & 0xFF;
            ui_TXMessage->multiRobot_data.FrameHead.dataLenth                 = 8;
            ui_TXMessage->multiRobot_data.CmdId                               = 0x0301;
            ui_TXMessage->multiRobot_data.Interactive_header_data.data_cmd_id = 0x203;
            ui_TXMessage->multiRobot_data.Interactive_header_data.sender_ID   = robot_id;

            p_uiDriver->p_crcInterface.pf_append_crc8(&ui_TXMessage->multiRobot_data.FrameHead.sof,
                                                      sizeof(ui_TXMessage->multiRobot_data.FrameHead));
            p_uiDriver->p_crcInterface.pf_append_crc16(&ui_TXMessage->multiRobot_data.FrameHead.sof, ROBOT_LEN);

            memcpy(&uiTxBuffer, &ui_TXMessage->multiRobot_data, ROBOT_LEN);
            p_uiDriver->p_usartDriverInterface.pf_write(uiTxBuffer, ROBOT_LEN);
            break;
        }
    }
}

int8_t bsp_ui_driver_init(void* p_container,

                          int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                          int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                          void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                          void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                          uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size)) {
    bsp_ui_driver_t* p_uiDriver = p_container;
    // usart drive

    if (pf_usart_init == NULL || pf_usart_deinit == NULL || pf_usart_write == NULL) {

        return 0;
    }
    p_uiDriver->p_usartDriverInterface.pf_init   = pf_usart_init;
    p_uiDriver->p_usartDriverInterface.pf_deinit = pf_usart_deinit;
    p_uiDriver->p_usartDriverInterface.pf_write  = pf_usart_write;

    // crc function
    if (pf_append_crc8 == NULL || pf_append_crc16 == NULL || pf_verify_crc16 == NULL) {

        return 0;
    }
    p_uiDriver->p_crcInterface.pf_append_crc8  = pf_append_crc8;
    p_uiDriver->p_crcInterface.pf_append_crc16 = pf_append_crc16;
    p_uiDriver->p_crcInterface.pf_verify_crc16 = pf_verify_crc16;

    // cap drive function
    p_uiDriver->pf_init                    = bsp_ui_driver_init;
    p_uiDriver->pf_drawArc                 = bsp_ui_driver_drawArc;
    p_uiDriver->pf_drawCircle              = bsp_ui_driver_drawCircle;
    p_uiDriver->pf_drawEllipse             = bsp_ui_driver_drawEllipse;
    p_uiDriver->pf_drawFloat               = bsp_ui_driver_drawFloat;
    p_uiDriver->pf_drawInt                 = bsp_ui_driver_drawInt;
    p_uiDriver->pf_drawLine                = bsp_ui_driver_drawLine;
    p_uiDriver->pf_drawRectangle           = bsp_ui_driver_drawRectangle;
    p_uiDriver->pf_drawString              = bsp_ui_driver_drawString;
    p_uiDriver->pf_deleteLay               = bsp_ui_driver_deleteLay;
    p_uiDriver->pf_deleteAll               = bsp_ui_driver_deleteAll;
    p_uiDriver->pf_Send                    = bsp_ui_driver_Send;
    p_uiDriver->pf_multiRobot_bulletRemain = bsp_ui_driver_multiRobot_bulletRemain;

    // init
    p_uiDriver->p_usartDriverInterface.pf_init();
    return 0;
}
