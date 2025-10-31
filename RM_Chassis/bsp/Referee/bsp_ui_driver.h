/******************************** Copyright (h) ***************************************
**
**
**
**---------------------------------File Info-------------------------------------------
** @file:               bsp_ui_driver.h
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
#ifndef __BSP_UI_DRIVER_H
#define __BSP_UI_DRIVER_H





/************************************头文件*******************************************/

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>



/************************************宏定义*******************************************/

#define UI_TX_BUF_NUM 128u



/***********************************接口数据声明**************************************/


typedef uint8_t ui_tx_array_t[UI_TX_BUF_NUM];

typedef __packed struct {
    uint8_t sof;
    uint16_t dataLenth;
    uint8_t seq;
    uint8_t crc8;
} tFrameHeader; // 5

/*****************UI******************/
enum {
    GRAPHIC_DELETE_LEN = 17,
    GRAPHIC_SINGLE_LEN = 30,
    GRAPHIC_TWO_LEN    = 45,
    GRAPHIC_FIVE_LEN   = 90,
    GRAPHIC_SENCE_LEN  = 120,
    CHARACTER_LEN      = 60,
    ROBOT_LEN          = 17,
};
/* UI绘制内容cmdID */
enum {

    UI_DataID_Delete   = 0x100,  // 客户端删除图形
    UI_DataID_Draw1    = 0x101,  // 客户端绘制1个图形
    UI_DataID_Draw2    = 0x102,  // 客户端绘制2个图形
    UI_DataID_Draw5    = 0x103,  // 客户端绘制5个图形
    UI_DataID_Draw7    = 0x104,  // 客户端绘制7个图形
    UI_DataID_DrawChar = 0x110,  // 客户端绘制字符图形
    UI_DataID_Robot    = 0x0201, // 多机通讯

};

/* UI删除操作 */
enum {
    UI_Delete_Invalid = 0, // 空操作
    UI_Delete_Layer   = 1, // 删除图层
    UI_Delete_All     = 2, // 删除所有
};

/* UI图形操作 */
enum {
    UI_Graph_invalid = 0, // 空操作
    UI_Graph_Add     = 1, // 增加图形
    UI_Graph_Change  = 2, // 修改图形
    UI_Graph_Delete  = 3, // 删除图形
};

/* UI图形类型 */
enum {
    UI_Graph_Line      = 0, // 直线
    UI_Graph_Rectangle = 1, // 矩形
    UI_Graph_Circle    = 2, // 整圆
    UI_Graph_Ellipse   = 3, // 椭圆
    UI_Graph_Arc       = 4, // 圆弧
    UI_Graph_Float     = 5, // 浮点型
    UI_Graph_Int       = 6, // 整形
    UI_Graph_String    = 7, // 字符型
};

/* UI图形颜色 */
enum {
    UI_Color_Main   = 0, // 红蓝主色
    UI_Color_Yellow = 1, // 黄色
    UI_Color_Green  = 2, // 绿色
    UI_Color_Orange = 3, // 橙色
    UI_Color_Purple = 4, // 紫色
    UI_Color_Pink   = 5, // 粉色
    UI_Color_Cyan   = 6, // 青色
    UI_Color_Black  = 7, // 黑色
    UI_Color_White  = 8, // 白色
};

// 内容ID data_cmd_id 长度（头结构长度+内容数据段长度）    功能说明
// 0x0200~0x02FF      6+n                                  己方机器人间通信
// 0x0100             6+2                                  客户端删除图形
// 0x0101             6+15                                 客户端绘制一个图形
// 0x0102             6+30                                 客户端绘制二个图形
// 0x0103             6+75                                 客户端绘制五个图形
// 0x0104             6+105                                客户端绘制七个图形
// 0x0110             6+45                                 客户端绘制字符图



// 机器人ID
typedef __packed struct {
    uint16_t data_cmd_id;
    uint16_t sender_ID;
    uint16_t receiver_ID;
} ext_student_interactive_header_data_t;

// 图形数据
typedef __packed struct {
    uint8_t graphic_name[3];    // 图形名
    uint32_t operate_tpye : 3;  // 操作类型
    uint32_t graphic_tpye : 3;  // 图形类型
    uint32_t layer        : 4;  // 图层
    uint32_t color        : 4;  // 颜色
    uint32_t start_angle  : 9;  // 起始角度
    uint32_t end_angle    : 9;  // 截止角度
    uint32_t width        : 10; // 线宽
    uint32_t start_x      : 11; // 起始坐标X
    uint32_t start_y      : 11; // 起始坐标Y
    uint32_t radius       : 10; // 半径
    uint32_t end_x        : 11; // 截止坐标X
    uint32_t end_y        : 11; // 截止坐标Y
} graphic_data_struct_t;        // 15


// 整形数据
typedef __packed struct {
    uint8_t graphic_name[3];    // 图形名
    uint32_t operate_tpye : 3;  // 操作类型
    uint32_t graphic_tpye : 3;  // 图形类型
    uint32_t layer        : 4;  // 图层
    uint32_t color        : 4;  // 颜色
    uint32_t start_angle  : 9;  // 起始角度
    uint32_t end_angle    : 9;  // 截止角度
    uint32_t width        : 10; // 线宽
    uint32_t start_x      : 11; // 起始坐标X
    uint32_t start_y      : 11; // 起始坐标Y
    int32_t num;
} int_data_struct_t;

typedef struct {
    uint8_t robotID;
    graphic_data_struct_t graphicData;
} uiQueueMsgTypeDef;


// 绘制整型
typedef __packed struct {
    int_data_struct_t grapic_data_struct;

} ext_client_custom_graphic_int_t;


// 字符型数据
typedef __packed struct {
    graphic_data_struct_t grapic_data_struct;
    uint8_t data[30];
} ext_client_custom_character_t;


// 绘制一个图形
typedef __packed struct {
    graphic_data_struct_t grapic_data_struct;

} ext_client_custom_graphic_single_t;


// 绘制两个图形
typedef __packed struct {
    graphic_data_struct_t grapic_data_struct[2];

} ext_client_custom_graphic_two_t;
// 绘制五个图形
typedef __packed struct {
    graphic_data_struct_t grapic_data_struct[5];


} ext_client_custom_graphic_five_t;
// 七图结构体
typedef __packed struct {
    graphic_data_struct_t grapic_data_struct[7];
} ext_client_custom_graphic_seven_t;

// 删除图形
typedef __packed struct {
    uint8_t operate_tpye;
    uint8_t layer;
} ext_client_custom_graphic_delete_t;


// 整数结构体
typedef __packed struct {
    tFrameHeader FrameHead;                                        // 5								   // 帧头
    uint16_t CmdId;                                                // 2							   // 命令码
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段） 6
    ext_client_custom_graphic_int_t Client_init_single;            // 图形数据（数据段）45
    uint16_t CRC16;                                                // 2
} init_single_t;
// 字符型结构体
typedef __packed struct {
    tFrameHeader FrameHead;                                        // 帧头
    uint16_t CmdId;                                                // 命令码
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段）
    ext_client_custom_character_t Client_character;                // 图形数据（数据段）
    uint16_t CRC16;
} character_t;
// 单图结构体
typedef __packed struct

{
    tFrameHeader FrameHead;                                        // 帧头
    uint16_t CmdId;                                                // 命令码
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段）6
    ext_client_custom_graphic_single_t Client_graphic_single;      // 图形数据（数据段）
    uint16_t CRC16;
} graphic_single_t;
// 两图结构体
typedef __packed struct {
    tFrameHeader FrameHead;                                        // 帧头
    uint16_t CmdId;                                                // 命令码
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段）
    ext_client_custom_graphic_two_t Client_graphic_two;            // 图形数据（数据段）
    uint16_t CRC16;
} graphic_two_t;
// 五图结构体
typedef __packed struct {
    tFrameHeader FrameHead;                                        // 帧头
    uint16_t CmdId;                                                // 命令码
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段）
    ext_client_custom_graphic_five_t Client_graphic_five;          // 图形数据（数据段）
    uint16_t CRC16;
} graphic_five_t;

// 七图结构体
typedef __packed struct {
    tFrameHeader FrameHead;                                        // 帧头
    uint16_t CmdId;                                                // 命令码
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段）
    ext_client_custom_graphic_seven_t Client_graphic_seven;        // 图形数据（数据段）
    uint16_t CRC16;
} graphic_seven_t;

// 删除图层结构体
typedef __packed struct {
    tFrameHeader FrameHead;                                        // 帧头 5
    uint16_t CmdId;                                                // 命令码 2
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段） 6
    ext_client_custom_graphic_delete_t Client_Dele;                // 图形数据（数据段）  2
    uint16_t CRC16;                                                //   2
} graphic_dele_t;

typedef __packed struct {
    tFrameHeader FrameHead;                                        // 帧头 5
    uint16_t CmdId;                                                // 命令码 2
    ext_student_interactive_header_data_t Interactive_header_data; // 交互数据接收信息（数据段） 6
    uint16_t bullet_remain;                                        // 图形数据（数据段）  2
    uint16_t CRC16;                                                //   2
} multiRobot_data_t;
// 图形数据（数据段）
typedef __packed struct {
    init_single_t init_single;
    character_t character;             // 字符型结构体
    graphic_single_t graphic_single;   // 单图结构体
    graphic_two_t graphic_two;         // 两图结构体
    graphic_five_t graphic_five;       // 五图结构体
    graphic_seven_t graphic_seven;     // 七图结构体
    graphic_dele_t graphic_dele;       // 删除图层结构体
    multiRobot_data_t multiRobot_data; // 多机通讯
} ui_TXMessage_t;



typedef struct {

    int8_t (*pf_init)(void);
    int8_t (*pf_deinit)(void);
    int8_t (*pf_write)(uint8_t* pdata, uint16_t size);

} bsp_ui_driver_usart_interface_t;

// Define the related functions about CRC driver
typedef struct {

    void (*pf_append_crc8)(uint8_t* pdata, uint16_t size);
    void (*pf_append_crc16)(uint8_t* pdata, uint32_t size);
    uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size);

} bsp_ui_driver_crc_interface_t;

typedef struct {
    bsp_ui_driver_usart_interface_t p_usartDriverInterface;
    bsp_ui_driver_crc_interface_t p_crcInterface;
    int8_t (*pf_init)(void* p_container,

                      int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                      int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                      void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                      void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                      uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));
    /*绘制直线*/
    void (*pf_drawLine)(graphic_data_struct_t* Graph,      // UI图形数据结构体指针
                        char GraphName[3],                 // 图形名 作为客户端的索引
                        uint8_t GraphOperate,              // UI图形操作 对应UI_Graph_XXX的4种操作
                        uint8_t Layer,                     // UI图形图层 [0,9]
                        uint8_t Color,                     // UI图形颜色 对应UI_Color_XXX的9种颜色
                        uint16_t Width,                    // 线宽
                        uint16_t StartX,                   // 起始坐标X
                        uint16_t StartY,                   // 起始坐标Y
                        uint16_t EndX,                     // 截止坐标X
                        uint16_t EndY);                    // 截止坐标Y
                                                           /*绘制矩形*/
    void (*pf_drawRectangle)(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                             char GraphName[3],            // 图形名 作为客户端的索引
                             uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                             uint8_t Layer,                // UI图形图层 [0,9]
                             uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                             uint16_t Width,               // 线宽
                             uint16_t StartX,              // 起始坐标X
                             uint16_t StartY,              // 起始坐标Y
                             uint16_t EndX,                // 截止坐标X
                             uint16_t EndY);               // 截止坐标Y
                                                           /*绘制整圆*/
    void (*pf_drawCircle)(graphic_data_struct_t* Graph,    // UI图形数据结构体指针
                          char GraphName[3],               // 图形名 作为客户端的索引
                          uint8_t GraphOperate,            // UI图形操作 对应UI_Graph_XXX的4种操作
                          uint8_t Layer,                   // UI图形图层 [0,9]
                          uint8_t Color,                   // UI图形颜色 对应UI_Color_XXX的9种颜色
                          uint16_t Width,                  // 线宽
                          uint16_t CenterX,                // 圆心坐标X
                          uint16_t CenterY,                // 圆心坐标Y
                          uint16_t Radius);                // 半径
                                                           /*绘制椭圆	*/
    void (*pf_drawEllipse)(graphic_data_struct_t* Graph,   // UI图形数据结构体指针
                           char GraphName[3],              // 图形名 作为客户端的索引
                           uint8_t GraphOperate,           // UI图形操作 对应UI_Graph_XXX的4种操作
                           uint8_t Layer,                  // UI图形图层 [0,9]
                           uint8_t Color,                  // UI图形颜色 对应UI_Color_XXX的9种颜色
                           uint16_t Width,                 // 线宽
                           uint16_t CenterX,               // 圆心坐标X
                           uint16_t CenterY,               // 圆心坐标Y
                           uint16_t XHalfAxis,             // X半轴长
                           uint16_t YHalfAxis);            // Y半轴长
    /*绘制圆弧	*/
    void (*pf_drawArc)(graphic_data_struct_t* Graph,   // UI图形数据结构体指针
                       char GraphName[3],              // 图形名 作为客户端的索引
                       uint8_t GraphOperate,           // UI图形操作 对应UI_Graph_XXX的4种操作
                       uint8_t Layer,                  // UI图形图层 [0,9]
                       uint8_t Color,                  // UI图形颜色 对应UI_Color_XXX的9种颜色
                       uint16_t StartAngle,            // 起始角度 [0,360]
                       uint16_t EndAngle,              // 截止角度 [0,360]
                       uint16_t Width,                 // 线宽
                       uint16_t CenterX,               // 圆心坐标X
                       uint16_t CenterY,               // 圆心坐标Y
                       uint16_t XHalfAxis,             // X半轴长
                       uint16_t YHalfAxis);            // Y半轴长
                                                       /*绘制小数	*/
    void (*pf_drawFloat)(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                         char GraphName[3],            // 图形名 作为客户端的索引
                         uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                         uint8_t Layer,                // UI图形图层 [0,9]
                         uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                         uint16_t NumberSize,          // 字体大小
                         uint16_t Significant,         // 有效位数
                         uint16_t Width,               // 线宽
                         uint16_t StartX,              // 起始坐标X
                         uint16_t StartY,              // 起始坐标Y
                         float FloatData);             // 数字内容
    /*绘制整数	*/
    void (*pf_drawInt)(graphic_data_struct_t* Graph, // UI图形数据结构体指针
                       char GraphName[3],            // 图形名 作为客户端的索引
                       uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                       uint8_t Layer,                // UI图形图层 [0,9]
                       uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                       uint16_t NumberSize,          // 字体大小
                       uint16_t Width,               // 线宽
                       uint16_t StartX,              // 起始坐标X
                       uint16_t StartY,              // 起始坐标Y
                       int32_t IntData);
    /*绘制字符	*/
    void (*pf_drawString)(graphic_data_struct_t* String,                   // UI图形数据结构体指针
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
                          char data[]);                                    // 发送的数据
    void (*pf_Send)(void* p_container, ui_TXMessage_t* ui_TXMessage, uint8_t robot_id, uint16_t drawID);
    void (*pf_deleteLay)(ext_client_custom_graphic_delete_t* graphic_delete, uint8_t lay);
    void (*pf_deleteAll)(ext_client_custom_graphic_delete_t* graphic_delete);
    void (*pf_multiRobot_bulletRemain)(multiRobot_data_t* multiRobot_data, uint8_t receiver_robotID,
                                       uint16_t bulletRemain);
} bsp_ui_driver_t;

/***********************************接口函数声明**************************************/
extern int8_t bsp_ui_driver_init(void* p_container,

                                 int8_t (*pf_usart_init)(void), int8_t (*pf_usart_deinit)(void),
                                 int8_t (*pf_usart_write)(uint8_t* pdata, uint16_t size),

                                 void (*pf_append_crc8)(uint8_t* pdata, uint16_t size),
                                 void (*pf_append_crc16)(uint8_t* pdata, uint32_t size),
                                 uint8_t (*pf_verify_crc16)(uint8_t* pdata, uint32_t size));

extern uint16_t GraphNum;
/*************************************************************************************/



#endif // __BSP_UI_DRIVER_H
