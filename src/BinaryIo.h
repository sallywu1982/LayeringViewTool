/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：BinaryIo.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》2.5、7.6
* 摘    要：缓存文件用的二进制顺序读写。字段按主机字节序（小端）逐个读写，
*           只在本机写入、本机读回，不跨平台。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef BINARY_IO_H
#define BINARY_IO_H

#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include "BasePara.h"
#include "LayeringError.h"

// 二进制顺序写
class CBinaryWriter
{
public:
    /*
    功能介绍：打开（新建或覆盖）文件准备写入
    函数输入参数：pathFile - 文件路径（宽字符）
    */
    explicit CBinaryWriter(const std::filesystem::path& pathFile);
    ~CBinaryWriter();

    /*
    功能介绍：文件是否已打开且至今没有写过失败
    函数返回值：正常返回 true
    */
    bool IsOk() const;

    /*
    功能介绍：取到目前为止是否出现过写失败（析构关闭文件后再判断更稳妥）
    函数返回值：正常返回 true
    */
    bool Flush();

    void WriteU1(u1 u1Value);
    void WriteU2(u2 u2Value);
    void WriteU4(u4 u4Value);
    void WriteI4(i4 i4Value);
    void WriteU8(u8 u8Value);
    void WriteI8(i8 i8Value);
    void WriteF4(f4 f4Value);
    void WriteF8(f8 f8Value);
    void WriteBytes(const void* pData, size_t u4Size);        // 原始字节
    void WriteStr(const std::string& strValue);               // 4 字节长度 + 内容（不含结尾 0）

private:
    std::ofstream m_theFile;
    bool m_bOk;
};

// 二进制顺序读
class CBinaryReader
{
public:
    explicit CBinaryReader(const std::filesystem::path& pathFile);

    bool IsOk() const;

    u1 ReadU1();
    u2 ReadU2();
    u4 ReadU4();
    i4 ReadI4();
    u8 ReadU8();
    i8 ReadI8();
    f4 ReadF4();
    f8 ReadF8();
    void ReadBytes(void* pData, size_t u4Size);
    bool ReadStr(std::string& strValue);                      // 失败返回 false

private:
    std::ifstream m_theFile;
    bool m_bOk;
};

// 内联实现-------------------------------------------------------------------
inline CBinaryWriter::CBinaryWriter(const std::filesystem::path& pathFile)
    : m_theFile(pathFile, std::ios::binary | std::ios::trunc), m_bOk(m_theFile.is_open())
{
}

inline CBinaryWriter::~CBinaryWriter()
{
    if (m_theFile.is_open())
    {
        m_theFile.flush();
        m_bOk = static_cast<bool>(m_theFile);
        m_theFile.close();
    }
}

inline bool CBinaryWriter::IsOk() const
{
    return m_bOk && (!m_theFile.is_open() || static_cast<bool>(m_theFile));
}

inline bool CBinaryWriter::Flush()
{
    m_theFile.flush();
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return m_bOk;
}

inline void CBinaryWriter::WriteU1(u1 u1Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&u1Value), 1);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteU2(u2 u2Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&u2Value), 2);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteU4(u4 u4Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&u4Value), 4);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteI4(i4 i4Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&i4Value), 4);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteU8(u8 u8Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&u8Value), 8);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteI8(i8 i8Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&i8Value), 8);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteF4(f4 f4Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&f4Value), 4);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteF8(f8 f8Value)
{
    m_theFile.write(reinterpret_cast<const char*>(&f8Value), 8);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteBytes(const void* pData, size_t u4Size)
{
    m_theFile.write(static_cast<const char*>(pData), static_cast<std::streamsize>(u4Size));
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline void CBinaryWriter::WriteStr(const std::string& strValue)
{
    WriteU4(static_cast<u4>(strValue.size()));
    WriteBytes(strValue.data(), strValue.size());
}

inline CBinaryReader::CBinaryReader(const std::filesystem::path& pathFile)
    : m_theFile(pathFile, std::ios::binary), m_bOk(m_theFile.is_open())
{
}

inline bool CBinaryReader::IsOk() const
{
    return m_bOk;
}

inline u1 CBinaryReader::ReadU1()
{
    u1 u1Value = 0;
    m_theFile.read(reinterpret_cast<char*>(&u1Value), 1);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return u1Value;
}

inline u2 CBinaryReader::ReadU2()
{
    u2 u2Value = 0;
    m_theFile.read(reinterpret_cast<char*>(&u2Value), 2);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return u2Value;
}

inline u4 CBinaryReader::ReadU4()
{
    u4 u4Value = 0;
    m_theFile.read(reinterpret_cast<char*>(&u4Value), 4);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return u4Value;
}

inline i4 CBinaryReader::ReadI4()
{
    i4 i4Value = 0;
    m_theFile.read(reinterpret_cast<char*>(&i4Value), 4);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return i4Value;
}

inline u8 CBinaryReader::ReadU8()
{
    u8 u8Value = 0;
    m_theFile.read(reinterpret_cast<char*>(&u8Value), 8);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return u8Value;
}

inline i8 CBinaryReader::ReadI8()
{
    i8 i8Value = 0;
    m_theFile.read(reinterpret_cast<char*>(&i8Value), 8);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return i8Value;
}

inline f4 CBinaryReader::ReadF4()
{
    f4 f4Value = 0.0F;
    m_theFile.read(reinterpret_cast<char*>(&f4Value), 4);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return f4Value;
}

inline f8 CBinaryReader::ReadF8()
{
    f8 f8Value = 0.0;
    m_theFile.read(reinterpret_cast<char*>(&f8Value), 8);
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
    return f8Value;
}

inline void CBinaryReader::ReadBytes(void* pData, size_t u4Size)
{
    m_theFile.read(static_cast<char*>(pData), static_cast<std::streamsize>(u4Size));
    m_bOk = m_bOk && static_cast<bool>(m_theFile);
}

inline bool CBinaryReader::ReadStr(std::string& strValue)
{
    static constexpr u4 u4MaxStrBytes = 64U * 1024U * 1024U;
    const u4 u4Size = ReadU4();
    if (!m_bOk || (u4Size > u4MaxStrBytes))
    {
        m_bOk = false;
        strValue.clear();
        return false;
    }
    strValue.resize(u4Size);
    if (u4Size > 0)
    {
        ReadBytes(&strValue[0], u4Size);
    }
    return m_bOk;
}

// 缓存文件的落盘
class CAtomicFile
{
public:
    /*
    功能介绍：把临时文件改成正式文件名（直接改名失败时先删旧文件再改名），避免中断留下半个缓存
    函数输入参数：pathTemp - 临时文件路径（宽字符）
                  pathFile - 正式文件路径（宽字符）
    函数返回值：i4 错误码，LV_OK 成功，LV_ERR_IO 失败
    */
    static i4 RenameTemp(const std::filesystem::path& pathTemp, const std::filesystem::path& pathFile)
    {
        std::error_code theError;
        std::filesystem::rename(pathTemp, pathFile, theError);
        if (!theError)
        {
            return LV_OK;
        }
        std::filesystem::remove(pathFile, theError);
        theError.clear();
        std::filesystem::rename(pathTemp, pathFile, theError);
        if (theError)
        {
            std::filesystem::remove(pathTemp, theError);
            return LV_ERR_IO;
        }
        return LV_OK;
    }
};

#endif // BINARY_IO_H
