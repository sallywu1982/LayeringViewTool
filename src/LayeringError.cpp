/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LayeringError.cpp
* 文件标识：见 LayeringError.h
* 摘    要：分层可视化工具的错误码与提示文字的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "LayeringError.h"

i4 CLvError::Text(i4 i4Code, std::string& strText)
{
    i4 i4Ret = 0;
    switch (i4Code)
    {
    case LV_OK:
        strText = "成功";
        break;
    case LV_ERR_CANCELLED:
        strText = "已取消";
        break;
    case LV_ERR_CONFIG:
        strText = "工作区配置缺失或键值非法";
        break;
    case LV_ERR_POS:
        strText = "POS 文件无法读取，或历元不在同一 GPS 周、周内秒不是严格递增";
        break;
    case LV_ERR_NOT_LAS:
        strText = "文件签名不是 LASF，不是 LAS 文件";
        break;
    case LV_ERR_VERSION:
        strText = "LAS 版本不在支持范围（支持 1.2、1.3、1.4、1.5）";
        break;
    case LV_ERR_FORMAT:
        strText = "点格式不在该 LAS 版本的允许范围";
        break;
    case LV_ERR_NO_GPS_TIME:
        strText = "点格式 0、2 没有 GPS 时间字段，无法按轨迹点查看";
        break;
    case LV_ERR_TIME_TYPE:
        strText = "LAS 的 GPS 时间不是 GPS 周内秒（全局编码第 0 位置位）";
        break;
    case LV_ERR_TIME_OFFSET:
        strText = "LAS 1.5 的时间偏移标志置位，暂不支持";
        break;
    case LV_ERR_LAZ:
        strText = "不支持 LAZ 压缩文件";
        break;
    case LV_ERR_HEADER:
        strText = "LAS 文件头字段非法（点数据偏移、记录长度或比例因子）";
        break;
    case LV_ERR_CORRUPT:
        strText = "文件损坏或无法识别的压缩格式（GPS 时间异常）";
        break;
    case LV_ERR_IO:
        strText = "文件读写失败";
        break;
    case LV_ERR_CACHE:
        strText = "缓存文件无法读取";
        break;
    case LV_ERR_RANSAC:
        strText = "RANSAC 输入点数不足";
        break;
    case LV_ERR_CELL_RANGE:
        strText = "越界点占比过半：POS 与 LAS 可能不是同一测区";
        break;
    case LV_ERR_NO_DATA:
        strText = "没有可评估的数据";
        break;
    default:
        strText = "未知错误";
        i4Ret = -1;
        break;
    }
    return i4Ret;
}
