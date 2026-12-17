/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LayeringError.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 12 章
* 摘    要：分层可视化工具的错误码与提示文字。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef LAYERING_ERROR_H
#define LAYERING_ERROR_H

#include <string>
#include "BasePara.h"

const i4 LV_OK = 0;                     // 成功
const i4 LV_ERR_CANCELLED = -1;         // 用户取消
const i4 LV_ERR_CONFIG = -10;           // 工作区配置缺失或键值非法
const i4 LV_ERR_POS = -20;              // POS 文件无法读取或校验不通过
const i4 LV_ERR_NOT_LAS = -30;          // 文件签名不是 LASF
const i4 LV_ERR_VERSION = -31;          // LAS 版本不在支持范围（1.2~1.5）
const i4 LV_ERR_FORMAT = -32;           // 点格式不在该版本的允许范围
const i4 LV_ERR_NO_GPS_TIME = -33;      // 点格式 0、2：没有 GPS 时间字段
const i4 LV_ERR_TIME_TYPE = -34;        // GPS 时间不是 GPS 周内秒（全局编码第 0 位置位）
const i4 LV_ERR_TIME_OFFSET = -35;      // LAS 1.5 的时间偏移标志置位，暂不支持
const i4 LV_ERR_LAZ = -36;              // LAZ 压缩文件，不支持
const i4 LV_ERR_HEADER = -37;           // 文件头字段非法（偏移、记录长度、比例因子）
const i4 LV_ERR_CORRUPT = -38;          // 文件损坏或无法识别的压缩格式
const i4 LV_ERR_IO = -39;               // 文件读写失败
const i4 LV_ERR_CACHE = -40;            // 缓存文件无法读取（按无效处理并重建）
const i4 LV_ERR_RANSAC = -50;           // RANSAC 输入点数不足
const i4 LV_ERR_CELL_RANGE = -51;       // 越界点占比过半（POS 与 LAS 不是同一测区）
const i4 LV_ERR_NO_DATA = -60;          // 没有可评估的数据

// 错误码对应的提示文字
class CLvError
{
public:
    /*
    功能介绍：取错误码对应的中文提示文字
    函数输入参数：i4Code - 错误码
    函数输出参数：strText - 提示文字（UTF-8）
    函数返回值：0 成功；错误码无对应文字时为 -1，strText 为“未知错误”
    */
    static i4 Text(i4 i4Code, std::string& strText);
};

#endif // LAYERING_ERROR_H
