/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：PathCodec.h
* 文件标识：路径编码转换工具
* 摘    要：提供窄字符串路径到宽字符文件系统路径的转换。工程以 /utf-8
*           编译，配置文件（SimpleIni 开启 SetUnicode）读出的路径是 UTF-8
*           字节，而窄路径构造（fs::path(std::string)、fopen、ifstream 等）
*           按系统 ANSI 代码页（GBK）解码，中文路径会因此乱码。统一在
*           I/O 边界调用本接口转换为宽路径，禁止窄字符串路径直传。
*
* 当前版本：1.0
* 提交 者：liyabo
* 完成日期：2026年9月21日
*/

#ifndef PATH_CODEC_H
#define PATH_CODEC_H

#include <filesystem>
#include <string>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace pathcodec
{
    /*
    功能介绍：窄字符串路径转宽字符路径。优先按 UTF-8 严格解码（配置文件
              读出的路径、/utf-8 编译的源码字面量均为 UTF-8）；解码失败时
              按 ANSI 代码页（GBK，主要来自命令行 argv）回退解码。
    函数输入参数：strPath - 窄字符串路径（UTF-8 或 ANSI 编码）
    函数返回值：宽字符路径，可直接用于 std::filesystem、ifstream 等接口
    */
    inline std::filesystem::path ToPath(const std::string& strPath)
    {
        if (strPath.empty())
        {
            return {};
        }

        // MB_ERR_INVALID_CHARS：含非法 UTF-8 序列时返回 0，据此回退 ANSI 解码
        int iWideLen = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS,
            strPath.c_str(), -1, nullptr, 0);
        if (iWideLen > 0)
        {
            std::wstring wstrPath(static_cast<size_t>(iWideLen) - 1, L'\0');
            MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS,
                strPath.c_str(), -1, &wstrPath[0], iWideLen);
            return std::filesystem::path(wstrPath);
        }

        // 非法 UTF-8：按 ANSI（GBK）字节流解码
        iWideLen = MultiByteToWideChar(CP_ACP, 0, strPath.c_str(), -1, nullptr, 0);
        if (iWideLen > 0)
        {
            std::wstring wstrPath(static_cast<size_t>(iWideLen) - 1, L'\0');
            MultiByteToWideChar(CP_ACP, 0, strPath.c_str(), -1, &wstrPath[0], iWideLen);
            return std::filesystem::path(wstrPath);
        }
        return {};
    }

    /*
    功能介绍：宽字符路径转 ANSI 窄字符串，供只接受窄路径的第三方接口使用
              （如 cv::FileStorage 内部走 fopen）。中文路径在 ANSI 代码页
              （GBK）下可完整表示，fopen 按 ANSI 解码后与实际路径一致。
    函数输入参数：pathIn - 宽字符路径
    函数返回值：ANSI 窄字符串路径
    */
    inline std::string ToNarrowAcp(const std::filesystem::path& pathIn)
    {
        return pathIn.string();
    }
}

#endif // PATH_CODEC_H
