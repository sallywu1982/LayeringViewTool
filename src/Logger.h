/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：Logger.h
* 文件标识：见《需求分析》NFR-7（日志为 UTF-8 带 BOM）
* 摘    要：日志：同时写控制台与日志文件（UTF-8 带 BOM）。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef LOGGER_H
#define LOGGER_H

#include <filesystem>
#include <string>
#include "BasePara.h"

class CLogger
{
public:
    /*
    功能介绍：打开日志文件（UTF-8 带 BOM，追加写）。路径为空时只输出到控制台。
              入口处已 SetConsoleOutputCP(CP_UTF8)，控制台按 UTF-8 解释输出。
    函数输入参数：pathLog - 日志文件路径（宽字符）
    函数返回值：0 成功；无法创建文件返回 -1（此后仍只输出到控制台）
    */
    static i4 Open(const std::filesystem::path& pathLog);

    /*
    功能介绍：写一行日志：控制台与日志文件各一行，文件内带时间戳
    函数输入参数：strMessage - 日志内容（UTF-8）
    */
    static void Write(const std::string& strMessage);

private:
    struct STLOGSTATE;                     // 日志文件与互斥锁（定义见 .cpp）

    /*
    功能介绍：取进程内唯一的日志状态（函数内静态量，首次调用时构造）
    函数返回值：日志状态的引用
    */
    static STLOGSTATE& GetState();
};

#endif // LOGGER_H
