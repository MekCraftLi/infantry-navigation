/**
 ***********************************************************************************************************************
 * @file           : Bsp-Figure-Driver.h
 * @brief          : UI驱动
 * @author         : 李嘉豪
 * @date           : 2025-5-15
 ***********************************************************************************************************************
 * @attention
 *
 * UI接口
 *
 ***********************************************************************************************************************
 **/




/* Define to prevent recursive inclusion -----------------------------------------------------------------------------*/

#ifndef BSP_UI_DRIVER_H
#define BSP_UI_DRIVER_H




/*-------- includes --------------------------------------------------------------------------------------------------*/

#include <stdint.h>




/*-------- typedef ---------------------------------------------------------------------------------------------------*/

typedef enum {
    FIGURE_LINE,
    FIGURE_RECTANGLE,
    FIGURE_CIRCLE,
    FIGURE_ELLIPSE,
    FIGURE_ARC,
    FIGURE_FLOAT,
    FIGURE_INT,
    FIGURE_STRING,
} FigureEnum;

typedef enum {
    FIGURE_DEL_NULL,
    FIGURE_DEL_LAYER,
    FIGURE_DEL_ALL,
    FIGURE_DEL_NAME,
} FigureDelEnum;

typedef enum {
    FIGURE_OPS_NULL,
    FIGURE_OPS_ADD,
    FIGURE_OPS_UPDATE,
    FIGURE_OPS_DEL,
} FigureOpsEnum;

typedef enum {
    FIGURE_COLOR_MAIN,
    FIGURE_COLOR_YELLOW,
    FIGURE_COLOR_GREEN,
    FIGURE_COLOR_ORANGE,
    FIGURE_COLOR_PURPLE,
    FIGURE_COLOR_PINK,
    FIGURE_COLOR_CYAN,
    FIGURE_COLOR_BLACK,
    FIGURE_COLOR_WHITE,
    FIGURE_COLOR_DEL,
} FigureColorEnum;

typedef enum {
    FIGURE_CMD_ID_DEL       = 0x0100,
    FIGURE_CMD_ID_PLOT_7    = 0x0104,
    FIGURE_CMD_ID_PLOT_CHAR = 0x0110,
} FigureCmdIDEnum;




// 通信帧头（5 Byte)
typedef __packed struct {
    uint8_t sof;
    uint16_t dataLenth;
    uint8_t seq;
    uint8_t crc8;
} FrameHeaderTypeDef;

// 交互数据头信息（6 Byte)
typedef __packed struct {
    uint16_t subCmdID;
    uint16_t senderID;
    uint16_t receiverID;
} InteractiveHeaderTypeDef;


// 图形绘制信息结构体(45 Byte)
typedef __packed struct {
    uint8_t figureName[3];   // 图形名 作为客户端的索引
    uint32_t opsType    : 3; // 操作类型
    uint32_t figureType : 3; // 图形类型
    uint32_t layer      : 4; // 图层
    uint32_t color      : 4; // 颜色
    uint32_t detailsA   : 9;
    uint32_t detailsB   : 9;
    uint32_t width      : 10; // 线宽
    uint32_t stOrCtrX   : 11; // 起始或圆心坐标X
    uint32_t stOrCtrY   : 11; // 起始或圆心坐标Y
    uint32_t detailsC   : 10;
    uint32_t detailsD   : 11;
    uint32_t detailsE   : 11;
} FigureDataTypeDef;

// 删除操作信息结构体(2 Byte)
typedef __packed struct {
    uint8_t deleteType;
    uint8_t layer;
} FigureDeleteTypeDef;




typedef struct {
    uint8_t figureName[3]; // 图形名 作为客户端的索引
    FigureOpsEnum opsType; // 操作类型
    uint8_t layer;         // 图层
    FigureColorEnum color; // 颜色
    uint16_t width;        // 线宽
    uint16_t stOrCtrX;     // 起始或圆心坐标X
    uint16_t stOrCtrY;     // 起始或圆心坐标Y
} FigureBasicInfoTypeDef;


typedef struct {

    uint8_t* pDataBuf;                          // 数据缓冲区
    uint16_t dataLen;                           // 数据长度
    uint8_t robotID;                            // 机器人ID
    FigureDataTypeDef* pFigureDataBuf;          // 发送用图形缓冲区
    FigureDeleteTypeDef* pFigureDelBuf;         // 发送用删除缓冲区
    void (*pfPlotCallback)(FigureDataTypeDef*); // 绘制回调函数
} FigureDriverTypeDef;

// 图形操作接口
typedef struct {
    void (*pfInit)(FigureDriverTypeDef*, uint8_t*, FigureDataTypeDef*, FigureDeleteTypeDef*,
                   void (*)(FigureDataTypeDef*));                                               // 初始化
    void (*pfPlotLine)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t);      // 绘制直线
    void (*pfPlotRectangle)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t); // 绘制矩形
    void (*pfPlotCircle)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t);              // 绘制圆
    void (*pfPlotEllipse)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t);   // 绘制椭圆
    void (*pfPlotArc)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t, uint16_t, uint16_t); // 绘制弧
    void (*pfPrintFloat)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, float);            // 绘制浮点数
    void (*pfPrintInt)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, int32_t);            // 绘制整数
    void (*pfPrintString)(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t, char*); // 绘制字符串
    void (*pfDelFigure)(FigureDriverTypeDef*, FigureDelEnum, uint8_t*);
} FigureOptIntfTypeDef;




/*-------- define ----------------------------------------------------------------------------------------------------*/





/*-------- macro -----------------------------------------------------------------------------------------------------*/





/*-------- variables -------------------------------------------------------------------------------------------------*/

extern FigureOptIntfTypeDef figureOptIntf; // 图形操作接口




/*-------- function prototypes ---------------------------------------------------------------------------------------*/





#endif /* BSP_UI_DRIVER_H */
