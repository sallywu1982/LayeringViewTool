/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LasTimeIndex.cpp
* 文件标识：见 LasTimeIndex.h
* 摘    要：LAS 文件的读取与时间索引的实现。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "LasTimeIndex.h"
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <QCryptographicHash>
#include <QFile>
#include "LasStruct.h"       // 1.2 点记录结构体，只用于编译期核对长度
#include "LayeringError.h"
#include "Logger.h"
#include "PathCodec.h"

// NTFS tracks metadata changes independently of the caller-restorable last-write time.
// For other filesystems, verify every byte, including records in the middle of the LAS.
static std::string LasIdentity(const std::filesystem::path& path)
{
    HANDLE file = CreateFileW(path.c_str(), FILE_READ_ATTRIBUTES,
        FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, 0, nullptr);
    if (file != INVALID_HANDLE_VALUE)
    {
        FILE_BASIC_INFO basic{};
        BY_HANDLE_FILE_INFORMATION info{};
        wchar_t fsName[32]{};
        const bool usable = GetVolumeInformationByHandleW(file, nullptr, 0, nullptr, nullptr, nullptr, fsName, 32)
            && _wcsicmp(fsName, L"NTFS") == 0
            && GetFileInformationByHandleEx(file, FileBasicInfo, &basic, sizeof(basic))
            && basic.ChangeTime.QuadPart != 0 && GetFileInformationByHandle(file, &info);
        CloseHandle(file);
        if (usable)
        {
            return "ntfs/" + std::to_string(info.dwVolumeSerialNumber) + "/" +
                std::to_string(info.nFileIndexHigh) + "/" + std::to_string(info.nFileIndexLow) + "/" +
                std::to_string(basic.ChangeTime.QuadPart);
        }
    }
    QFile input(QString::fromStdWString(path.wstring()));
    QCryptographicHash hash(QCryptographicHash::Sha256);
    if (!input.open(QIODevice::ReadOnly) || !hash.addData(&input) || input.error() != QFileDevice::NoError)
    {
        return {};
    }
    return "sha256/" + hash.result().toHex().toStdString();
}

// 1.2 的文件头与点记录长度（third_party/LasStruct.h）与本模块按偏移读取的口径必须一致
static_assert(227 == sizeof(STLasHead), "LAS 1.2 文件头应为 227 字节");
static_assert(96 == offsetof(STLasHead, ulOffsetToPointData), "点数据偏移字段应在第 96 字节");
static_assert(28 == sizeof(STPointStyle1), "点格式 1 的记录长度应为 28 字节");
static_assert(34 == sizeof(STPointStyle3), "点格式 3 的记录长度应为 34 字节");
static_assert(57 == sizeof(STPointStyle4), "点格式 4 的记录长度应为 57 字节");
static_assert(63 == sizeof(STPointStyle5), "点格式 5 的记录长度应为 63 字节");

i4 CLasTimeIndex::ParseHeader(const std::string& strPath, STLasHeader& theHead)
{
    // 入口检查：路径非空且是常规文件
    theHead = STLasHeader();
    theHead.m_strPath = strPath;
    const std::filesystem::path pathLas = pathcodec::ToPath(strPath);
    std::error_code theError;
    if (pathLas.empty() || !std::filesystem::is_regular_file(pathLas, theError))
    {
        return LV_ERR_IO;
    }

    // LAZ：按扩展名判断
    std::string strExt = pathLas.extension().u8string();
    std::transform(strExt.begin(), strExt.end(), strExt.begin(),
        [](unsigned char u1Char) { return static_cast<char>(std::tolower(u1Char)); });
    if (".laz" == strExt)
    {
        return LV_ERR_LAZ;
    }

    std::ifstream inFile(pathLas, std::ios::binary);
    if (!inFile.is_open())
    {
        return LV_ERR_IO;
    }
    u1 arrHead[i4HeadBytes] = {};
    inFile.read(reinterpret_cast<char*>(arrHead), sizeof(arrHead));
    if ((inFile.gcount() < i4Las12HeadBytes) || (0 != std::memcmp(arrHead, "LASF", 4)))
    {
        return LV_ERR_NOT_LAS;
    }
    i4 i4Ret = CheckVersion(arrHead, theHead);
    if (LV_OK == i4Ret)
    {
        i4Ret = ReadLayout(arrHead, theHead);
    }
    if (LV_OK == i4Ret)
    {
        i4Ret = CompleteFileInfo(pathLas, theHead);
    }
    if (LV_OK == i4Ret)
    {
        i4Ret = DetectLaszip(inFile, theHead);
    }
    return i4Ret;
}

CLasTimeIndex::CLasTimeIndex()
{
}

CLasTimeIndex::~CLasTimeIndex()
{
}

i4 CLasTimeIndex::LoadCache(const std::string& strPath, const std::string& strCachePath)
{
    std::lock_guard<std::mutex> theGuard(m_theFileMutex);
    const std::filesystem::path pathCache = pathcodec::ToPath(strCachePath);
    std::error_code theError;
    if (!std::filesystem::is_regular_file(pathCache, theError))
    {
        return LV_ERR_CACHE;
    }
    CBinaryReader theReader(pathCache);
    if (!theReader.IsOk())
    {
        return LV_ERR_CACHE;
    }
    u1 arrMagic[8] = {};
    theReader.ReadBytes(arrMagic, sizeof(arrMagic));
    if (!theReader.IsOk() || (0 != std::memcmp(arrMagic, arrCacheMagic, sizeof(arrMagic))))
    {
        return LV_ERR_CACHE;
    }

    // 文件头部分（字段顺序与 WriteCache 一致）
    STLasHeader theHead;
    theHead.m_strPath = strPath;
    theHead.m_u8FileSize = theReader.ReadU8();
    theHead.m_i8ModifyTime = theReader.ReadI8();
    theReader.ReadStr(theHead.m_strFileIdentity);
    theHead.m_u1VersionMajor = theReader.ReadU1();
    theHead.m_u1VersionMinor = theReader.ReadU1();
    theHead.m_u1PointFormat = theReader.ReadU1();
    theHead.m_u2HeaderSize = theReader.ReadU2();
    theHead.m_u4OffsetToPointData = theReader.ReadU4();
    theHead.m_u2RecordLength = theReader.ReadU2();
    theHead.m_u8PointCount = theReader.ReadU8();
    theHead.m_u4VlrCount = theReader.ReadU4();
    theHead.m_u2GlobalEncoding = theReader.ReadU2();
    theHead.m_f8ScaleX = theReader.ReadF8();
    theHead.m_f8ScaleY = theReader.ReadF8();
    theHead.m_f8ScaleZ = theReader.ReadF8();
    theHead.m_f8OffsetX = theReader.ReadF8();
    theHead.m_f8OffsetY = theReader.ReadF8();
    theHead.m_f8OffsetZ = theReader.ReadF8();
    theHead.m_i4GpsTimeOffset = theReader.ReadI4();
    const u4 u4BlockCount = theReader.ReadU4();
    if (!theReader.IsOk() || (u4BlockCount > u4MaxBlocks)
        || (1 != theHead.m_u1VersionMajor) || (theHead.m_u1VersionMinor < 2) || (theHead.m_u1VersionMinor > 5)
        || (theHead.m_u1PointFormat >= 11)
        || (theHead.m_u2RecordLength < static_cast<u2>(arrMinRecordLength[theHead.m_u1PointFormat]))
        || (theHead.m_i4GpsTimeOffset < 0)
        || (theHead.m_i4GpsTimeOffset + 8 > static_cast<i4>(theHead.m_u2RecordLength))
        || (theHead.m_u8FileSize < theHead.m_u4OffsetToPointData)
        || (theHead.m_u8PointCount > (theHead.m_u8FileSize - theHead.m_u4OffsetToPointData) / theHead.m_u2RecordLength))
    {
        return LV_ERR_CACHE;
    }

    // 与当前的 LAS 文件比对：大小、修改时间
    const i4 i4Ret = MatchLas(pathcodec::ToPath(strPath), theHead);
    if (LV_OK != i4Ret)
    {
        return i4Ret;
    }
    return ReadBlocks(theReader, theHead, u4BlockCount);
}

i4 CLasTimeIndex::Scan(STLasHeader& theHead, const std::string& strCachePath,
                       const PointFn& fnPoint, const ProgressFn& fnProgress)
{
    std::lock_guard<std::mutex> theGuard(m_theFileMutex);
    // 入口检查：路径非空、记录长度非 0
    m_vecBlocks.clear();
    m_theHead = STLasHeader();
    m_bLoaded = false;
    m_theFile.close();
    if (theHead.m_strPath.empty() || (0 == theHead.m_u2RecordLength))
    {
        return LV_ERR_HEADER;
    }
    const std::filesystem::path pathLas = pathcodec::ToPath(theHead.m_strPath);
    std::error_code theError;
    const u8 u8FileSize = std::filesystem::file_size(pathLas, theError);
    if (theError)
    {
        return LV_ERR_IO;
    }

    // 文件比文件头声明的短：按实际长度截断点数
    u8 u8Available = 0;
    if (u8FileSize > theHead.m_u4OffsetToPointData)
    {
        u8Available = (u8FileSize - theHead.m_u4OffsetToPointData) / theHead.m_u2RecordLength;
    }
    if (theHead.m_u8PointCount > u8Available)
    {
        theHead.m_u8PointCount = u8Available;
    }
    theHead.m_u8FileSize = u8FileSize;
    theHead.m_i8ModifyTime = std::filesystem::last_write_time(pathLas, theError).time_since_epoch().count();
    if (theError)
    {
        return LV_ERR_IO;
    }
    m_theHead = theHead;

    std::ifstream inFile(pathLas, std::ios::binary);
    if (!inFile.is_open())
    {
        m_theHead = STLasHeader();
        return LV_ERR_IO;
    }
    inFile.seekg(static_cast<std::streamoff>(theHead.m_u4OffsetToPointData));
    if (!inFile)
    {
        m_theHead = STLasHeader();
        return LV_ERR_IO;
    }
    std::vector<STLasBlock> vecBlocks;
    i4 i4Ret = ScanAll(inFile, fnPoint, fnProgress, vecBlocks);
    if (LV_OK == i4Ret)
    {
        // 异常检测：GPS 时间的总跨度超过两周，判为文件损坏或未识别的压缩格式
        f8 f8Min = (std::numeric_limits<f8>::infinity)();
        f8 f8Max = -(std::numeric_limits<f8>::infinity)();
        for (const STLasBlock& theBlock : vecBlocks)
        {
            f8Min = (std::min<f8>)(f8Min, theBlock.m_f8MinTime);
            f8Max = (std::max<f8>)(f8Max, theBlock.m_f8MaxTime);
        }
        if ((theHead.m_u8PointCount > 0) && (f8Max - f8Min > f8MaxTimeSpan))
        {
            i4Ret = LV_ERR_CORRUPT;
        }
    }
    if (LV_OK != i4Ret)
    {
        m_theHead = STLasHeader();
        return i4Ret;
    }
    if (MatchLas(pathLas, m_theHead) != LV_OK)
    {
        return LV_ERR_IO;  // Input changed during the scan.
    }
    theHead = m_theHead;
    m_vecBlocks.swap(vecBlocks);
    m_bLoaded = true;
    if (!strCachePath.empty())
    {
        const i4 i4WriteRet = WriteCache(strCachePath);
        if (LV_OK != i4WriteRet)
        {
            CLogger::Write("时间索引缓存写入失败：" + strCachePath);
            return i4WriteRet;
        }
    }
    return LV_OK;
}

i4 CLasTimeIndex::QueryWindow(f8 f8Begin, f8 f8End, const PointFn& fnPoint) const
{
    // 入口检查：回调非空、索引已载入
    if (!fnPoint)
    {
        return LV_ERR_CONFIG;
    }
    std::lock_guard<std::mutex> theGuard(m_theFileMutex);
    if (!m_bLoaded)
    {
        return LV_ERR_CACHE;
    }
    if (m_vecBlocks.empty())
    {
        return LV_OK;
    }
    if (!m_theFile.is_open())
    {
        m_theFile.open(pathcodec::ToPath(m_theHead.m_strPath), std::ios::binary);
        if (!m_theFile.is_open())
        {
            return LV_ERR_IO;
        }
    }

    std::vector<STLasRun> vecRuns;
    CollectRuns(f8Begin, f8End, vecRuns);
    for (const STLasRun& theRun : vecRuns)
    {
        const i4 i4Ret = ReadRun(theRun, f8Begin, f8End, fnPoint);
        if (LV_OK != i4Ret)
        {
            return i4Ret;
        }
    }
    return LV_OK;
}

const STLasHeader& CLasTimeIndex::Header() const
{
    return m_theHead;
}

const std::vector<STLasBlock>& CLasTimeIndex::Blocks() const
{
    return m_vecBlocks;
}

bool CLasTimeIndex::IsLoaded() const
{
    std::lock_guard<std::mutex> theGuard(m_theFileMutex);
    return m_bLoaded;
}

i4 CLasTimeIndex::WriteCache(const std::string& strCachePath) const
{
    // 先写带唯一序号的临时文件，成功后改名，避免中断或同文件并发扫描时冲突
    static std::atomic<u4> u4TempSeq{0};
    const std::filesystem::path pathCache = pathcodec::ToPath(strCachePath);
    std::filesystem::path pathTemp = pathCache;
    pathTemp += ".tmp." + std::to_string(u4TempSeq.fetch_add(1));
    bool bOk = false;
    {
        CBinaryWriter theWriter(pathTemp);
        if (theWriter.IsOk())
        {
            theWriter.WriteBytes(arrCacheMagic, sizeof(arrCacheMagic));
            theWriter.WriteU8(m_theHead.m_u8FileSize);
            theWriter.WriteI8(m_theHead.m_i8ModifyTime);
            theWriter.WriteStr(m_theHead.m_strFileIdentity);
            theWriter.WriteU1(m_theHead.m_u1VersionMajor);
            theWriter.WriteU1(m_theHead.m_u1VersionMinor);
            theWriter.WriteU1(m_theHead.m_u1PointFormat);
            theWriter.WriteU2(m_theHead.m_u2HeaderSize);
            theWriter.WriteU4(m_theHead.m_u4OffsetToPointData);
            theWriter.WriteU2(m_theHead.m_u2RecordLength);
            theWriter.WriteU8(m_theHead.m_u8PointCount);
            theWriter.WriteU4(m_theHead.m_u4VlrCount);
            theWriter.WriteU2(m_theHead.m_u2GlobalEncoding);
            theWriter.WriteF8(m_theHead.m_f8ScaleX);
            theWriter.WriteF8(m_theHead.m_f8ScaleY);
            theWriter.WriteF8(m_theHead.m_f8ScaleZ);
            theWriter.WriteF8(m_theHead.m_f8OffsetX);
            theWriter.WriteF8(m_theHead.m_f8OffsetY);
            theWriter.WriteF8(m_theHead.m_f8OffsetZ);
            theWriter.WriteI4(m_theHead.m_i4GpsTimeOffset);
            theWriter.WriteU4(static_cast<u4>(m_vecBlocks.size()));
            bOk = WriteBlocks(theWriter) && theWriter.Flush();
        }
    }
    if (!bOk)
    {
        std::error_code theError;
        std::filesystem::remove(pathTemp, theError);
        return LV_ERR_IO;
    }
    return CAtomicFile::RenameTemp(pathTemp, pathCache);
}

bool CLasTimeIndex::WriteBlocks(CBinaryWriter& theWriter) const
{
    for (const STLasBlock& theBlock : m_vecBlocks)
    {
        theWriter.WriteU8(theBlock.m_u8FirstRecord);
        theWriter.WriteU4(theBlock.m_u4RecordCount);
        theWriter.WriteF8(theBlock.m_f8MinTime);
        theWriter.WriteF8(theBlock.m_f8MaxTime);
        theWriter.WriteU4(0);           // 保留字段
    }
    return theWriter.Flush();
}

i4 CLasTimeIndex::CheckVersion(const u1* pHead, STLasHeader& theHead)
{
    // 版本：只支持 1.2、1.3、1.4、1.5
    const u1 u1Major = pHead[24];
    const u1 u1Minor = pHead[25];
    const bool bVersionOk = (1 == u1Major)
        && ((2 == u1Minor) || (3 == u1Minor) || (4 == u1Minor) || (5 == u1Minor));
    if (!bVersionOk)
    {
        return LV_ERR_VERSION;
    }

    // 点格式：1.2、1.3 为 0~5；1.4 为 0~10；1.5 为 6~10
    const u1 u1Format = pHead[104];
    bool bFormatOk = false;
    if (5 == u1Minor)
    {
        bFormatOk = (u1Format >= 6) && (u1Format <= 10);
    }
    else if (4 == u1Minor)
    {
        bFormatOk = (u1Format <= 10);
    }
    else
    {
        bFormatOk = (u1Format <= 5);
    }
    if (!bFormatOk)
    {
        return LV_ERR_FORMAT;
    }

    // 点格式 0、2 没有 GPS 时间字段
    if ((0 == u1Format) || (2 == u1Format))
    {
        return LV_ERR_NO_GPS_TIME;
    }

    // GPS 时间须为 GPS 周内秒：全局编码第 0 位未置位；1.5 的时间偏移标志（第 6 位）未置位
    const u2 u2GlobalEncoding = ReadU2(pHead + 6);
    if (0 != (u2GlobalEncoding & 0x0001))
    {
        return LV_ERR_TIME_TYPE;
    }
    if ((5 == u1Minor) && (0 != (u2GlobalEncoding & 0x0040)))
    {
        return LV_ERR_TIME_OFFSET;
    }

    theHead.m_u1VersionMajor = u1Major;
    theHead.m_u1VersionMinor = u1Minor;
    theHead.m_u1PointFormat = u1Format;
    theHead.m_u2GlobalEncoding = u2GlobalEncoding;
    theHead.m_i4GpsTimeOffset = (u1Format <= 5) ? 20 : 22;
    return LV_OK;
}

i4 CLasTimeIndex::ReadLayout(const u1* pHead, STLasHeader& theHead)
{
    // 文件头长度、点数据偏移、记录长度
    const u2 u2HeaderSize = ReadU2(pHead + 94);
    const u4 u4OffsetToPointData = ReadU4(pHead + 96);
    const u2 u2RecordLength = ReadU2(pHead + 105);
    const i4 i4MinRecordLength = arrMinRecordLength[theHead.m_u1PointFormat];
    const i4 i4MinHeaderBytes = (theHead.m_u1VersionMinor >= 4) ? 375 : i4Las12HeadBytes;
    if ((u2HeaderSize < static_cast<u2>(i4MinHeaderBytes))
        || (u4OffsetToPointData < static_cast<u4>(u2HeaderSize))
        || (u2RecordLength < i4MinRecordLength))
    {
        return LV_ERR_HEADER;
    }

    // 比例因子不得为 0
    const f8 f8ScaleX = ReadF8(pHead + 131);
    const f8 f8ScaleY = ReadF8(pHead + 139);
    const f8 f8ScaleZ = ReadF8(pHead + 147);
    if ((std::fabs(f8ScaleX) <= f8MinScale) || (std::fabs(f8ScaleY) <= f8MinScale)
        || (std::fabs(f8ScaleZ) <= f8MinScale))
    {
        return LV_ERR_HEADER;
    }

    // 点数：1.2、1.3 取 32 位字段；1.4、1.5 先取 32 位字段，为 0 再取 64 位字段
    const u4 u4LegacyCount = ReadU4(pHead + 107);
    u8 u8PointCount = static_cast<u8>(u4LegacyCount);
    if ((theHead.m_u1VersionMinor >= 4) && (0 == u4LegacyCount))
    {
        u8PointCount = ReadU8(pHead + 247);
    }

    theHead.m_u2HeaderSize = u2HeaderSize;
    theHead.m_u4OffsetToPointData = u4OffsetToPointData;
    theHead.m_u2RecordLength = u2RecordLength;
    theHead.m_u4VlrCount = ReadU4(pHead + 100);
    theHead.m_f8ScaleX = f8ScaleX;
    theHead.m_f8ScaleY = f8ScaleY;
    theHead.m_f8ScaleZ = f8ScaleZ;
    theHead.m_f8OffsetX = ReadF8(pHead + 155);
    theHead.m_f8OffsetY = ReadF8(pHead + 163);
    theHead.m_f8OffsetZ = ReadF8(pHead + 171);
    theHead.m_u8PointCount = u8PointCount;
    return LV_OK;
}

i4 CLasTimeIndex::CompleteFileInfo(const std::filesystem::path& pathLas, STLasHeader& theHead)
{
    std::error_code theError;
    const u8 u8FileSize = std::filesystem::file_size(pathLas, theError);
    if (theError)
    {
        return LV_ERR_IO;
    }
    // 点数字段为 0：按文件长度推算
    if ((0 == theHead.m_u8PointCount) && (u8FileSize > theHead.m_u4OffsetToPointData))
    {
        theHead.m_u8PointCount = (u8FileSize - theHead.m_u4OffsetToPointData) / theHead.m_u2RecordLength;
    }
    theHead.m_u8FileSize = u8FileSize;
    theHead.m_i8ModifyTime = std::filesystem::last_write_time(pathLas, theError).time_since_epoch().count();
    if (theError)
    {
        return LV_ERR_IO;
    }
    theHead.m_strFileIdentity = LasIdentity(pathLas);
    return theHead.m_strFileIdentity.empty() ? LV_ERR_IO : LV_OK;
}

i4 CLasTimeIndex::DetectLaszip(std::ifstream& inFile, const STLasHeader& theHead)
{
    // 文件头之后没有变长记录：直接通过
    const u4 u4VlrBytes = theHead.m_u4OffsetToPointData - static_cast<u4>(theHead.m_u2HeaderSize);
    if ((0 == theHead.m_u4VlrCount) || (u4VlrBytes < static_cast<u4>(i4VlrHeaderBytes)))
    {
        return LV_OK;
    }
    inFile.clear();
    inFile.seekg(static_cast<std::streamoff>(theHead.m_u2HeaderSize));
    u1 arrVlr[i4VlrHeaderBytes] = {};
    const u4 u4MaxVlr = (std::min<u4>)(theHead.m_u4VlrCount, static_cast<u4>(i4MaxVlrScan));
    for (u4 i = 0; i < u4MaxVlr; ++i)
    {
        inFile.read(reinterpret_cast<char*>(arrVlr), i4VlrHeaderBytes);
        if (inFile.gcount() != i4VlrHeaderBytes)
        {
            break;
        }
        if (0 == std::memcmp(arrVlr + 2, arrLaszipUserId, sizeof(arrLaszipUserId)))
        {
            return LV_ERR_LAZ;
        }
        // 变长记录头（54 字节）之后是记录内容，内容长度记在头的第 20 字节
        const u2 u2ContentLength = ReadU2(arrVlr + 20);
        inFile.seekg(static_cast<std::streamoff>(u2ContentLength), std::ios::cur);
    }
    return LV_OK;
}

i4 CLasTimeIndex::MatchLas(const std::filesystem::path& pathLas, const STLasHeader& theHead)
{
    std::error_code theError;
    if (!std::filesystem::is_regular_file(pathLas, theError))
    {
        return LV_ERR_IO;
    }
    if (std::filesystem::file_size(pathLas, theError) != theHead.m_u8FileSize)
    {
        return LV_ERR_CACHE;
    }
    const i8 i8ModifyTime = std::filesystem::last_write_time(pathLas, theError).time_since_epoch().count();
    if (theError || i8ModifyTime != theHead.m_i8ModifyTime || theHead.m_strFileIdentity.empty()
        || LasIdentity(pathLas) != theHead.m_strFileIdentity)
    {
        return LV_ERR_CACHE;
    }
    return LV_OK;
}

i4 CLasTimeIndex::ReadBlocks(CBinaryReader& theReader, const STLasHeader& theHead, u4 u4BlockCount)
{
    // 块数须与点数吻合
    const u8 u8Expected = (theHead.m_u8PointCount + i4LasBlockRecords - 1) / i4LasBlockRecords;
    if (u8Expected != u4BlockCount)
    {
        return LV_ERR_CACHE;
    }
    std::vector<STLasBlock> vecBlocks;
    vecBlocks.reserve(u4BlockCount);
    for (u4 i = 0; i < u4BlockCount; ++i)
    {
        STLasBlock theBlock;
        theBlock.m_u8FirstRecord = theReader.ReadU8();
        theBlock.m_u4RecordCount = theReader.ReadU4();
        theBlock.m_f8MinTime = theReader.ReadF8();
        theBlock.m_f8MaxTime = theReader.ReadF8();
        theReader.ReadU4();             // 保留字段
        if ((0 == theBlock.m_u4RecordCount)
            || (theBlock.m_u4RecordCount > static_cast<u4>(i4LasBlockRecords))
            || (theBlock.m_u8FirstRecord >= theHead.m_u8PointCount)
            || (static_cast<u8>(theBlock.m_u4RecordCount) > theHead.m_u8PointCount - theBlock.m_u8FirstRecord)
            || !std::isfinite(theBlock.m_f8MinTime) || !std::isfinite(theBlock.m_f8MaxTime))
        {
            return LV_ERR_CACHE;
        }
        vecBlocks.push_back(theBlock);
    }
    if (!theReader.IsOk())
    {
        return LV_ERR_CACHE;
    }
    m_theHead = theHead;
    m_vecBlocks.swap(vecBlocks);
    m_bLoaded = true;
    m_theFile.close();
    return LV_OK;
}

i4 CLasTimeIndex::ScanAll(std::ifstream& inFile, const PointFn& fnPoint, const ProgressFn& fnProgress,
                          std::vector<STLasBlock>& vecBlocks) const
{
    const u2 u2RecordLength = m_theHead.m_u2RecordLength;
    std::vector<u1> vecBuffer(static_cast<size_t>(i4LasBlockRecords) * u2RecordLength);
    u8 u8Done = 0;
    while (u8Done < m_theHead.m_u8PointCount)
    {
        const u4 u4Take = static_cast<u4>((std::min<u8>)(m_theHead.m_u8PointCount - u8Done, i4LasBlockRecords));
        const size_t u4Bytes = static_cast<size_t>(u4Take) * u2RecordLength;
        inFile.read(reinterpret_cast<char*>(vecBuffer.data()), static_cast<std::streamsize>(u4Bytes));
        if (inFile.gcount() != static_cast<std::streamsize>(u4Bytes))
        {
            return LV_ERR_IO;
        }
        STLasBlock theBlock;
        theBlock.m_u8FirstRecord = u8Done;
        theBlock.m_u4RecordCount = u4Take;
        const i4 i4Ret = ScanBlock(vecBuffer.data(), u4Take, theBlock, fnPoint);
        if (LV_OK != i4Ret)
        {
            return i4Ret;
        }
        vecBlocks.push_back(theBlock);
        u8Done += u4Take;
        if (fnProgress)
        {
            const i4 i4Percent = static_cast<i4>(u8Done * 100 / m_theHead.m_u8PointCount);
            if (!fnProgress(i4Percent))
            {
                return LV_ERR_CANCELLED;
            }
        }
    }
    return LV_OK;
}

i4 CLasTimeIndex::ScanBlock(const u1* pBuffer, u4 u4Take, STLasBlock& theBlock, const PointFn& fnPoint) const
{
    const u2 u2RecordLength = m_theHead.m_u2RecordLength;
    const i4 i4TimeOffset = m_theHead.m_i4GpsTimeOffset;
    theBlock.m_f8MinTime = (std::numeric_limits<f8>::infinity)();
    theBlock.m_f8MaxTime = -(std::numeric_limits<f8>::infinity)();
    for (u4 i = 0; i < u4Take; ++i)
    {
        const u1* pRecord = pBuffer + static_cast<size_t>(i) * u2RecordLength;
        const f8 f8Time = ReadF8(pRecord + i4TimeOffset);
        if (std::isnan(f8Time))
        {
            return LV_ERR_CORRUPT;
        }
        if (f8Time < theBlock.m_f8MinTime)
        {
            theBlock.m_f8MinTime = f8Time;
        }
        if (f8Time > theBlock.m_f8MaxTime)
        {
            theBlock.m_f8MaxTime = f8Time;
        }
        if (fnPoint)
        {
            STLasPoint thePoint;
            DecodeXyz(pRecord, m_theHead, thePoint);
            thePoint.m_f8GpsTime = f8Time;
            thePoint.m_u8RecordIndex = theBlock.m_u8FirstRecord + i;
            fnPoint(thePoint);
        }
    }
    return LV_OK;
}

void CLasTimeIndex::CollectRuns(f8 f8Begin, f8 f8End, std::vector<STLasRun>& vecRuns) const
{
    u8 u8NextRecord = 0;
    for (const STLasBlock& theBlock : m_vecBlocks)
    {
        if ((theBlock.m_f8MinTime > f8End) || (theBlock.m_f8MaxTime < f8Begin))
        {
            continue;
        }
        // 与上一个入选的块首尾相接：并入上一个区间
        if (!vecRuns.empty() && (u8NextRecord == theBlock.m_u8FirstRecord))
        {
            vecRuns.back().m_u8RecordCount += static_cast<u8>(theBlock.m_u4RecordCount);
        }
        else
        {
            STLasRun theRun;
            theRun.m_u8FirstRecord = theBlock.m_u8FirstRecord;
            theRun.m_u8RecordCount = static_cast<u8>(theBlock.m_u4RecordCount);
            vecRuns.push_back(theRun);
        }
        u8NextRecord = theBlock.m_u8FirstRecord + theBlock.m_u4RecordCount;
    }
}

i4 CLasTimeIndex::ReadRun(const STLasRun& theRun, f8 f8Begin, f8 f8End, const PointFn& fnPoint) const
{
    const u2 u2RecordLength = m_theHead.m_u2RecordLength;
    const i4 i4TimeOffset = m_theHead.m_i4GpsTimeOffset;
    u8 u8First = theRun.m_u8FirstRecord;
    u8 u8Left = theRun.m_u8RecordCount;
    while (u8Left > 0)
    {
        // 每次最多读一块，避免大区间一次占满内存
        const u4 u4Take = static_cast<u4>((std::min<u8>)(u8Left, static_cast<u8>(i4LasBlockRecords)));
        const size_t u4Bytes = static_cast<size_t>(u4Take) * u2RecordLength;
        if (m_vecQueryBuffer.size() < u4Bytes)
        {
            m_vecQueryBuffer.resize(u4Bytes);
        }
        m_theFile.clear();
        const std::streamoff nOffset = static_cast<std::streamoff>(m_theHead.m_u4OffsetToPointData)
            + static_cast<std::streamoff>(u8First) * u2RecordLength;
        m_theFile.seekg(nOffset);
        m_theFile.read(reinterpret_cast<char*>(m_vecQueryBuffer.data()), static_cast<std::streamsize>(u4Bytes));
        if (m_theFile.gcount() != static_cast<std::streamsize>(u4Bytes))
        {
            return LV_ERR_IO;
        }
        for (u4 i = 0; i < u4Take; ++i)
        {
            const u1* pRecord = m_vecQueryBuffer.data() + static_cast<size_t>(i) * u2RecordLength;
            const f8 f8Time = ReadF8(pRecord + i4TimeOffset);
            if ((f8Time < f8Begin) || (f8Time > f8End))
            {
                continue;
            }
            STLasPoint thePoint;
            DecodeXyz(pRecord, m_theHead, thePoint);
            thePoint.m_f8GpsTime = f8Time;
            thePoint.m_u8RecordIndex = u8First + i;
            fnPoint(thePoint);
        }
        u8First += u4Take;
        u8Left -= u4Take;
    }
    return LV_OK;
}

u2 CLasTimeIndex::ReadU2(const u1* pData)
{
    u2 u2Value = 0;
    std::memcpy(&u2Value, pData, 2);
    return u2Value;
}

u4 CLasTimeIndex::ReadU4(const u1* pData)
{
    u4 u4Value = 0;
    std::memcpy(&u4Value, pData, 4);
    return u4Value;
}

u8 CLasTimeIndex::ReadU8(const u1* pData)
{
    u8 u8Value = 0;
    std::memcpy(&u8Value, pData, 8);
    return u8Value;
}

f8 CLasTimeIndex::ReadF8(const u1* pData)
{
    f8 f8Value = 0.0;
    std::memcpy(&f8Value, pData, 8);
    return f8Value;
}

void CLasTimeIndex::DecodeXyz(const u1* pRecord, const STLasHeader& theHead, STLasPoint& thePoint)
{
    i4 i4X = 0;
    i4 i4Y = 0;
    i4 i4Z = 0;
    std::memcpy(&i4X, pRecord, 4);
    std::memcpy(&i4Y, pRecord + 4, 4);
    std::memcpy(&i4Z, pRecord + 8, 4);
    thePoint.m_f8X = static_cast<f8>(i4X) * theHead.m_f8ScaleX + theHead.m_f8OffsetX;
    thePoint.m_f8Y = static_cast<f8>(i4Y) * theHead.m_f8ScaleY + theHead.m_f8OffsetY;
    thePoint.m_f8Z = static_cast<f8>(i4Z) * theHead.m_f8ScaleZ + theHead.m_f8OffsetZ;
    // LAS 1.2~1.5 点格式 0~10：UserData 均在第 17 字节；PointSourceID 在点格式 0~5 为第 18 字节，6~10 为第 20 字节
    thePoint.m_u1UserData = pRecord[17];
    thePoint.m_u2PointSourceId = ReadU2(pRecord + ((theHead.m_u1PointFormat <= 5) ? 18 : 20));
}
