/**
 ***********************************************************************************************************************
 * @file           : Bsp-Figure-Driver.c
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




/* ------- includes --------------------------------------------------------------------------------------------------*/

#include "Bsp-Figure-Driver.h"
#include <stdlib.h>




/* ------- typedef ---------------------------------------------------------------------------------------------------*/





/* ------- define ----------------------------------------------------------------------------------------------------*/





/* ------- macro -----------------------------------------------------------------------------------------------------*/

#define PTR_NOT_NULL_ASSERT(x)                                                                                         \
    do {                                                                                                               \
        if ((x) == NULL) {                                                                                             \
            while (1)                                                                                                  \
                ;                                                                                                      \
        }                                                                                                              \
    } while (0);




/* ------- function prototypes ---------------------------------------------------------------------------------------*/

static void figureOptIntfInit(FigureDriverTypeDef*, uint8_t*, FigureDataTypeDef*, FigureDeleteTypeDef*,
                              void (*)(FigureDataTypeDef*));
static void plotLine(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t);
static void plotRectangle(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t);
static void plotCircle(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t);
static void plotEllipse(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t);
static void plotArc(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, uint16_t, uint16_t, uint16_t);
static void printFloat(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, float);
static void printInt(FigureDriverTypeDef*, FigureBasicInfoTypeDef*, uint16_t, int32_t);
static void delFigure(FigureDriverTypeDef*, FigureDelEnum, uint8_t*);




/* ------- variables -------------------------------------------------------------------------------------------------*/

// 虚函数表
FigureOptIntfTypeDef figureOptIntf = {
    .pfInit          = figureOptIntfInit, // 初始化接口
    .pfPlotLine      = plotLine,          // 绘制直线
    .pfPrintFloat    = printFloat,        // 绘制浮点数
    .pfPlotRectangle = plotRectangle,     // 绘制矩形
    .pfPlotCircle    = plotCircle,        // 绘制圆
    .pfPlotEllipse   = plotEllipse,       // 绘制椭圆
    .pfPlotArc       = plotArc,           // 绘制弧
    .pfPrintInt      = printInt,          // 绘制整数
    .pfDelFigure     = delFigure,         // 删除图形

};




/* ------- function implement ----------------------------------------------------------------------------------------*/

/**
 * @brief 初始化图形操作接口
 * @param pFigureDriver 图形驱动结构体指针
 * @param pDataBuf 数据缓冲区指针
 * @param pFigureDataBuf 图形数据缓冲区指针
 * @param pFigureDelBuf 图形删除缓冲区指针
 */
static void figureOptIntfInit(FigureDriverTypeDef* pFigureDriver, uint8_t* pDataBuf, FigureDataTypeDef* pFigureDataBuf,
                              FigureDeleteTypeDef* pFigureDelBuf, void (*callback)(FigureDataTypeDef*)) {
    PTR_NOT_NULL_ASSERT(pFigureDriver);
    PTR_NOT_NULL_ASSERT(pDataBuf);
    PTR_NOT_NULL_ASSERT(pFigureDataBuf);
    PTR_NOT_NULL_ASSERT(pFigureDelBuf);
    PTR_NOT_NULL_ASSERT(callback);

    pFigureDriver->pDataBuf       = pDataBuf;
    pFigureDriver->dataLen        = 0;
    pFigureDriver->robotID        = 0;
    pFigureDriver->pFigureDataBuf = pFigureDataBuf;
    pFigureDriver->pFigureDelBuf  = pFigureDelBuf;
    pFigureDriver->pfPlotCallback = callback;
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 * @brief 绘制直线
 *
 * @param pFigureDriver 图形驱动结构体指针
 * @param pFigureBasicInfo 图形基本信息结构体指针
 * @param StartX 起始坐标X
 * @param StartY 起始坐标Y
 * @param EndX 截止坐标X
 * @param EndY 截止坐标Y
 */
void plotLine(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t endX,
              uint16_t endY) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];

    pFigureData->figureType    = FIGURE_LINE;

    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    pFigureData->detailsA      = 0;
    pFigureData->detailsB      = 0;
    pFigureData->detailsC      = 0;
    pFigureData->detailsD      = endX;
    pFigureData->detailsE      = endY;

    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制矩形
 *
 * @param pFigureDriver 图形绘制驱动
 * @param pFigureBasicInfo 图形基本信息
 * @param endX 对角顶点坐标X
 * @param endY 对角顶点坐标Y
 */
void plotRectangle(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t endX,
                   uint16_t endY) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];

    pFigureData->figureType    = FIGURE_RECTANGLE;

    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    pFigureData->detailsA      = 0;
    pFigureData->detailsB      = 0;
    pFigureData->detailsC      = 0;

    pFigureData->detailsD      = endX;
    pFigureData->detailsE      = endY;

    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 * @brief 绘制正圆
 *
 * @param pFigureDriver
 * @param pFigureBasicInfo
 * @param radius
 */
static void plotCircle(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t radius) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];

    pFigureData->figureType    = FIGURE_CIRCLE;

    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    pFigureData->detailsA      = 0;
    pFigureData->detailsB      = 0;
    pFigureData->detailsC      = 0;
    // 半径
    pFigureData->detailsD      = radius;

    // 绘制图形
    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 绘制椭圆
 *
 * @param pFigureDriver
 * @param pFigureBasicInfo
 * @param radiusX
 * @param radiusY
 */
static void plotEllipse(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t radiusX,
                        uint16_t radiusY) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];

    pFigureData->figureType    = FIGURE_ELLIPSE;

    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    // 半径
    pFigureData->detailsA      = 0;
    // 半径
    pFigureData->detailsB      = 0;
    // 半径
    pFigureData->detailsC      = 0;
    // 半径
    pFigureData->detailsD      = radiusX;
    // 半径
    pFigureData->detailsE      = radiusY;

    // 绘制图形
    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 * @brief 绘制弧线
 *
 * @param pFigureDriver
 * @param pFigureBasicInfo
 * @param radiusX
 * @param radiusY
 * @param startAngle
 * @param endAngle
 */
static void plotArc(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t radiusX,
                    uint16_t radiusY, uint16_t startAngle, uint16_t endAngle) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];

    pFigureData->figureType    = FIGURE_ARC;

    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    // 半径
    pFigureData->detailsA      = startAngle;
    // 半径
    pFigureData->detailsB      = endAngle;
    // 半径
    pFigureData->detailsC      = 0;
    // 半径
    pFigureData->detailsD      = radiusX;
    // 半径
    pFigureData->detailsE      = radiusY;

    // 绘制图形
    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 * @brief 绘制浮点数
 *
 * @param pFigureDriver
 * @param pFigureBasicInfo
 * @param fontSize
 * @param floatData
 */
static void printFloat(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t fontSize,
                       float floatData) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];

    pFigureData->figureType    = FIGURE_FLOAT;

    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    pFigureData->detailsA      = fontSize;
    pFigureData->detailsB      = 0;

    uint32_t floatDataTemp     = floatData * 1000;
    pFigureData->detailsC      = floatDataTemp & 0x3FF;
    pFigureData->detailsD      = (floatDataTemp >> 10) & 0x7FF;
    pFigureData->detailsE      = (floatDataTemp >> 21) & 0x7FF;


    // 绘制图形
    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
-------------------------------------------------------------------------------------------------------------------------
*/
/**
 * @brief 绘制整数
 *
 * @param pFigureDriver
 * @param pFigureBasicInfo
 * @param fontSize
 * @param intData
 */
static void printInt(FigureDriverTypeDef* pFigureDriver, FigureBasicInfoTypeDef* pFigureBasicInfo, uint16_t fontSize,
                     int32_t intData) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    pFigureData->figureName[0] = pFigureBasicInfo->figureName[0];
    pFigureData->figureName[1] = pFigureBasicInfo->figureName[1];
    pFigureData->figureName[2] = pFigureBasicInfo->figureName[2];
    pFigureData->figureType    = FIGURE_INT;
    pFigureData->opsType       = pFigureBasicInfo->opsType;
    pFigureData->layer         = pFigureBasicInfo->layer;
    pFigureData->color         = pFigureBasicInfo->color;
    pFigureData->width         = pFigureBasicInfo->width;
    pFigureData->stOrCtrX      = pFigureBasicInfo->stOrCtrX;
    pFigureData->stOrCtrY      = pFigureBasicInfo->stOrCtrY;
    pFigureData->detailsA      = fontSize;
    pFigureData->detailsB      = 0;
    pFigureData->detailsC      = intData & 0x3FF;
    pFigureData->detailsD      = (intData >> 10) & 0x7FF;
    pFigureData->detailsE      = (intData >> 21) & 0x7FF;
    // 绘制图形
    pFigureDriver->pfPlotCallback(pFigureData);
}

/*
------------------------------------------------------------------------------------------------------------------------
*/

/**
 *@brief 删除图形：删除图层、删除图形、删除所有图形
 *
 * @param pFigureDriver
 * @param delType
 * @param pFigureName
 */
static void delFigure(FigureDriverTypeDef* pFigureDriver, FigureDelEnum delType, uint8_t* pFigureName) {
    FigureDataTypeDef* pFigureData = pFigureDriver->pFigureDataBuf;

    PTR_NOT_NULL_ASSERT(pFigureData);
    PTR_NOT_NULL_ASSERT(&pFigureDriver->pFigureDataBuf);

    switch (delType) {
        case FIGURE_DEL_NAME: {
            pFigureData->opsType       = FIGURE_OPS_DEL;
            pFigureData->figureName[0] = pFigureName[0];
            pFigureData->figureName[1] = pFigureName[1];
            pFigureData->figureName[2] = pFigureName[2];

        } break;

        case FIGURE_DEL_LAYER: {
            pFigureData->color   = FIGURE_COLOR_DEL;
            pFigureData->opsType = FIGURE_DEL_LAYER;
            pFigureData->layer   = *pFigureName;
        } break;


        case FIGURE_DEL_ALL: {
            pFigureData->color   = FIGURE_COLOR_DEL;
            pFigureData->opsType = FIGURE_DEL_ALL;

        } break;
    }

    // 绘制图形
    pFigureDriver->pfPlotCallback(pFigureData);
}
