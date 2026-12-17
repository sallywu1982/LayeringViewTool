/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LasTimeIndex.h
* 文件标识：见《分层可视化工具详细设计_2026-11-26.md》第 2 章
* 摘    要：LAS 文件的读取与时间索引。文件头和点记录的解析只在本模块出现
*           （按版本、点格式分派），其后的模块只用解析后的坐标与 GPS 时间。
*           LAS 文件内的 GPS 时间不保证单调，时间索引按记录块记最小/最大时间，
*           查询时逐块比对，不做二分查找。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#ifndef LAS_TIME_INDEX_H
#define LAS_TIME_INDEX_H

#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <vector>
#include "BinaryIo.h"
#include "LayeringTypes.h"

// LAS 文件头（各版本通用的字段）
struct STLasHeader
{
    std::string m_strPath;                   // LAS 路径（UTF-8 字节的窄字符串，I/O 时经 pathcodec::ToPath）
    u1  m_u1VersionMajor = 0;                // 版本主号
    u1  m_u1VersionMinor = 0;                // 版本次号
    u1  m_u1PointFormat = 0;                 // 点格式（Point Data Record Format）
    u2  m_u2HeaderSize = 0;                  // 文件头长度（字节）
    u4  m_u4OffsetToPointData = 0;           // 第一个点记录相对文件起始的偏移（字节）
    u2  m_u2RecordLength = 0;                // 单条点记录长度（字节）
    u8  m_u8PointCount = 0;                  // 点记录数
    u4  m_u4VlrCount = 0;                    // 变长记录（VLR）个数
    u2  m_u2GlobalEncoding = 0;              // 全局编码标志
    f8  m_f8ScaleX = 1.0;                    // 比例因子
    f8  m_f8ScaleY = 1.0;
    f8  m_f8ScaleZ = 1.0;
    f8  m_f8OffsetX = 0.0;                   // 坐标偏移
    f8  m_f8OffsetY = 0.0;
    f8  m_f8OffsetZ = 0.0;
    i4  m_i4GpsTimeOffset = 0;               // 点记录内 GPS 时间字段的字节偏移（20 或 22）
    u8  m_u8FileSize = 0;                    // 文件大小（缓存校验用）
    std::string m_strFileIdentity;           // 文件变更标识或内容摘要
    i8  m_i8ModifyTime = 0;                  // 修改时间（缓存校验用）
};

// 记录块：一块连续记录的序号范围与其中的最小、最大 GPS 时间
struct STLasBlock
{
    u8  m_u8FirstRecord = 0;                 // 块内第一条记录的序号
    u4  m_u4RecordCount = 0;                 // 块内记录数（最后一块可不足）
    f8  m_f8MinTime = 0.0;                   // 块内点 GPS 时间的最小值
    f8  m_f8MaxTime = 0.0;                   // 块内点 GPS 时间的最大值
};

class CLasTimeIndex
{
public:
    typedef std::function<void(const STLasPoint&)> PointFn;      // 逐点回调
    typedef std::function<bool(i4 i4Percent)> ProgressFn;        // 进度回调，返回 false 表示取消

    /*
    功能介绍：解析 LAS 文件头并判断是否支持（版本、点格式、时间类型、LAZ）
    函数输入参数：strPath - LAS 路径（UTF-8 字节）
    函数输出参数：theHead - 文件头字段
    函数返回值：i4 错误码，0 成功，负值失败（见 LayeringError.h）
    */
    static i4 ParseHeader(const std::string& strPath, STLasHeader& theHead);

    CLasTimeIndex();
    ~CLasTimeIndex();

    /*
    功能介绍：校验并载入时间索引缓存（LAS 的大小或修改时间不一致时判为无效）
    函数输入参数：strPath      - LAS 路径（UTF-8 字节）
                  strCachePath - 缓存文件路径（UTF-8 字节）
    函数返回值：i4 错误码，0 成功；缓存不存在、损坏或与 LAS 不一致返回 LV_ERR_CACHE
    */
    i4 LoadCache(const std::string& strPath, const std::string& strCachePath);

    /*
    功能介绍：流式扫描 LAS，建立记录块时间索引，并把每条记录解析后交给回调
              fnPoint（统计模块用它在同一次扫描里做单元统计）；扫描完成后写时间索引缓存
    函数输入参数：strCachePath - 时间索引缓存文件路径（UTF-8 字节），为空则不写缓存
                  fnPoint      - 每读到一条记录调用一次；为空则只建索引
                  fnProgress   - 每读完一块调用一次，参数为 0~100；返回 false 表示取消
    函数输出参数：theHead      - 文件头字段（文件比声明短时点数被截断）
    函数返回值：i4 错误码，0 成功，负值失败；被取消返回 LV_ERR_CANCELLED
    */
    i4 Scan(STLasHeader& theHead, const std::string& strCachePath,
            const PointFn& fnPoint, const ProgressFn& fnProgress);

    /*
    功能介绍：读取 GPS 时间落在 [f8Begin, f8End] 内（含端点）的全部点
    函数输入参数：f8Begin、f8End - 时间窗起止（GPS 周内秒）
                  fnPoint       - 每读到一个窗内的点调用一次
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 QueryWindow(f8 f8Begin, f8 f8End, const PointFn& fnPoint) const;

    /*
    功能介绍：取文件头
    函数返回值：文件头的常引用
    */
    const STLasHeader& Header() const;

    /*
    功能介绍：取记录块表
    函数返回值：记录块数组的常引用
    */
    const std::vector<STLasBlock>& Blocks() const;

    /*
    功能介绍：索引是否已载入（记录块表非空）
    函数返回值：已载入返回 true
    */
    bool IsLoaded() const;

private:
    /*
    功能介绍：把当前的文件头与记录块表写成时间索引缓存（先写临时文件，成功后改名）
    函数输入参数：strCachePath - 缓存文件路径（UTF-8 字节）
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 WriteCache(const std::string& strCachePath) const;

    /*
    功能介绍：把记录块表逐块写入缓存并落到磁盘
    函数输入参数：theWriter - 已写完文件头部分的写入对象
    函数返回值：写入正常返回 true
    */
    bool WriteBlocks(CBinaryWriter& theWriter) const;

    /*
    功能介绍：核对版本、点格式、时间类型与时间偏移标志（文件头字节 24、25、104、6）
    函数输入参数：pHead - 已读入的文件头字节
    函数输出参数：theHead - 版本、点格式、全局编码、GPS 时间偏移
    函数返回值：i4 错误码，0 成功，负值失败
    */
    static i4 CheckVersion(const u1* pHead, STLasHeader& theHead);

    /*
    功能介绍：读取文件头中的布局字段与点数字段（文件头字节 94~171、247）
    函数输入参数：pHead - 已读入的文件头字节
    函数输出参数：theHead - 文件头长度、点数据偏移、记录长度、点数、变长记录个数、比例与偏移
    函数返回值：i4 错误码，0 成功；字段非法返回 LV_ERR_HEADER
    */
    static i4 ReadLayout(const u1* pHead, STLasHeader& theHead);

    /*
    功能介绍：补全文件大小与修改时间；点数字段为 0 时按文件长度推算
    函数输入参数：pathLas - LAS 路径（宽字符）
    函数输出参数：theHead - 点数、文件大小、修改时间
    函数返回值：i4 错误码，0 成功，负值失败
    */
    static i4 CompleteFileInfo(const std::filesystem::path& pathLas, STLasHeader& theHead);

    /*
    功能介绍：检查文件头之后的变长记录里是否有 laszip 的记录（LAZ 压缩文件）
    函数输入参数：inFile  - 已打开的 LAS 文件流
                  theHead - 文件头字段
    函数返回值：i4 错误码，0 成功；是 LAZ 返回 LV_ERR_LAZ
    */
    static i4 DetectLaszip(std::ifstream& inFile, const STLasHeader& theHead);

    /*
    功能介绍：核对缓存中的文件头与当前 LAS 文件是否一致（文件存在、大小、修改时间）
    函数输入参数：pathLas - LAS 路径（宽字符）
                  theHead - 缓存中的文件头字段
    函数返回值：i4 错误码，0 成功；LAS 不存在返回 LV_ERR_IO，不一致返回 LV_ERR_CACHE
    */
    static i4 MatchLas(const std::filesystem::path& pathLas, const STLasHeader& theHead);

    /*
    功能介绍：从缓存读入记录块表（块数须与点数吻合），成功后装入本对象
    函数输入参数：theReader     - 已读到块表起始位置的读入对象
                  theHead       - 缓存中的文件头字段
                  u4BlockCount  - 块数
    函数返回值：i4 错误码，0 成功；读失败或块数与点数不吻合返回 LV_ERR_CACHE
    */
    i4 ReadBlocks(CBinaryReader& theReader, const STLasHeader& theHead, u4 u4BlockCount);

    /*
    功能介绍：从点数据起始位置逐块读到文件末尾，逐块调用 ScanBlock
    函数输入参数：inFile     - 已定位到点数据起始位置的文件流
                  fnPoint    - 逐点回调（可为空）
                  fnProgress - 进度回调（可为空），返回 false 表示取消
    函数输出参数：vecBlocks  - 记录块表
    函数返回值：i4 错误码，0 成功，负值失败；被取消返回 LV_ERR_CANCELLED
    */
    i4 ScanAll(std::ifstream& inFile, const PointFn& fnPoint, const ProgressFn& fnProgress,
               std::vector<STLasBlock>& vecBlocks) const;

    /*
    功能介绍：解析一块记录，统计块内最小/最大 GPS 时间，并逐点回调
    函数输入参数：pBuffer - 块的起始字节；u4Take - 块内记录数；fnPoint - 逐点回调（可为空）
    函数输出参数：theBlock - 块的最小/最大 GPS 时间（首记录序号、记录数须已填好）
    函数返回值：i4 错误码，0 成功；GPS 时间为 NaN 返回 LV_ERR_CORRUPT
    */
    i4 ScanBlock(const u1* pBuffer, u4 u4Take, STLasBlock& theBlock, const PointFn& fnPoint) const;

    // 连续的查询区间（记录数用 u8，避免超大 LAS 合并块时 u4 溢出）
    struct STLasRun
    {
        u8 m_u8FirstRecord = 0;
        u8 m_u8RecordCount = 0;
    };

    /*
    功能介绍：挑出与时间窗 [f8Begin, f8End] 有交集的记录块，相邻的合并成连续区间
    函数输入参数：f8Begin、f8End - 时间窗起止
    函数输出参数：vecRuns - 连续区间
    */
    void CollectRuns(f8 f8Begin, f8 f8End, std::vector<STLasRun>& vecRuns) const;

    /*
    功能介绍：读取一个连续区间，把时间落在 [f8Begin, f8End] 内的点逐个回调
    函数输入参数：theRun - 连续区间；f8Begin、f8End - 时间窗起止；fnPoint - 逐点回调
    函数返回值：i4 错误码，0 成功，负值失败
    */
    i4 ReadRun(const STLasRun& theRun, f8 f8Begin, f8 f8End, const PointFn& fnPoint) const;

    /*
    功能介绍：从字节缓冲读小端整数或浮点数
    函数输入参数：pData - 起始字节
    函数返回值：读到的值
    */
    static u2 ReadU2(const u1* pData);
    static u4 ReadU4(const u1* pData);
    static u8 ReadU8(const u1* pData);
    static f8 ReadF8(const u1* pData);

    /*
    功能介绍：解析一条点记录的坐标（raw × scale + offset）
    函数输入参数：pRecord - 记录起始字节；theHead - 文件头（比例与偏移）
    函数输出参数：thePoint - 解析结果
    */
    static void DecodeXyz(const u1* pRecord, const STLasHeader& theHead, STLasPoint& thePoint);

    static constexpr char arrCacheMagic[8] = {'L', 'V', 'L', 'T', 'I', '0', '0', '2'};   // 缓存文件标识
    static constexpr char arrLaszipUserId[14] = {'l', 'a', 's', 'z', 'i', 'p', ' ', 'e', 'n', 'c', 'o', 'd', 'e', 'd'};
    static constexpr i4 i4HeadBytes = 393;             // 读入的文件头字节数（1.5 文件头长度）
    static constexpr i4 i4Las12HeadBytes = 227;        // 1.2 文件头长度，文件短于此值判为损坏
    static constexpr i4 i4VlrHeaderBytes = 54;         // 变长记录（VLR）头的长度
    static constexpr i4 i4MaxVlrScan = 100000;         // 检查 LAZ 时最多核对的变长记录个数
    static constexpr u4 u4MaxBlocks = 100000000;       // 记录块数上限，超过判为缓存损坏
    static constexpr f8 f8MaxTimeSpan = 1209600.0;     // 两周的秒数，GPS 时间跨度超过它即判为文件损坏
    static constexpr f8 f8MinScale = 1.0e-10;          // 比例因子绝对值小于等于它判为 0

    // 各点格式的最小记录长度（字节），下标为点格式
    static constexpr i4 arrMinRecordLength[11] = {20, 28, 26, 34, 57, 63, 30, 36, 38, 59, 67};

    STLasHeader m_theHead;                   // 文件头
    std::vector<STLasBlock> m_vecBlocks;     // 记录块表，按首记录序号升序
    bool m_bLoaded = false;                  // 索引是否已载入（兼容 0 点 LAS）
    mutable std::mutex m_theFileMutex;       // 保护查询文件流、读缓冲与索引状态的并发访问
    mutable std::ifstream m_theFile;         // 查询用的文件流（首次查询时打开）
    mutable std::vector<u1> m_vecQueryBuffer;   // 查询读缓冲（重复使用，避免每次分配）
};

#endif // LAS_TIME_INDEX_H
