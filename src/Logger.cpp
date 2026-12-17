/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：Logger.cpp
* 文件标识：见 Logger.h
* 摘    要：日志的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "Logger.h"
#include <chrono>
#include <ctime>
#include <fstream>
#include <iostream>
#include <mutex>

// 日志文件与互斥锁
struct CLogger::STLOGSTATE
{
    std::ofstream m_theFile;
    std::mutex m_theMutex;
};

CLogger::STLOGSTATE& CLogger::GetState()
{
    // 函数内静态量：全进程唯一，首次调用时构造
    static STLOGSTATE theState;
    return theState;
}

i4 CLogger::Open(const std::filesystem::path& pathLog)
{
    STLOGSTATE& theState = GetState();
    std::lock_guard<std::mutex> theGuard(theState.m_theMutex);
    if (theState.m_theFile.is_open())
    {
        theState.m_theFile.close();
    }
    if (pathLog.empty())
    {
        return 0;
    }
    std::error_code theError;
    if (pathLog.has_parent_path())
    {
        std::filesystem::create_directories(pathLog.parent_path(), theError);
    }
    // 以追加方式打开前先检查原文件是否已存在且非空，避免 std::ios::app 下 tellp() 初值为 0 导致重复写 BOM
    theError.clear();
    const bool bExists = std::filesystem::exists(pathLog, theError) && !theError;
    theError.clear();
    const u8 u8OldSize = bExists ? std::filesystem::file_size(pathLog, theError) : 0;
    const bool bWriteBom = !bExists || theError || (0 == u8OldSize);

    theState.m_theFile.open(pathLog, std::ios::binary | std::ios::app);
    if (!theState.m_theFile.is_open())
    {
        return -1;
    }
    if (bWriteBom)
    {
        const u1 arrBom[3] = {0xEF, 0xBB, 0xBF};
        theState.m_theFile.write(reinterpret_cast<const char*>(arrBom), 3);
    }
    return 0;
}

void CLogger::Write(const std::string& strMessage)
{
    STLOGSTATE& theState = GetState();
    std::lock_guard<std::mutex> theGuard(theState.m_theMutex);
    std::cout << strMessage << std::endl;
    if (theState.m_theFile.is_open())
    {
        const std::time_t timeNow = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::tm tmNow = {};
        localtime_s(&tmNow, &timeNow);
        char arrStamp[32] = {};
        std::strftime(arrStamp, sizeof(arrStamp), "[%H:%M:%S] ", &tmNow);
        theState.m_theFile << arrStamp << strMessage << "\n";
        theState.m_theFile.flush();
    }
}
