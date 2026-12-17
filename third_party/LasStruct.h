/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：LasStruct.h
* 文件标识：见 LAS 文件解析结构体定义
* 摘    要：定义 LAS 文件解析所需的文件头、点数据记录等结构体。
*           结构体字段顺序与 LAS 文件二进制格式保持一致。
*
* 当前版本：1.0
* 提交 者：liyabo
* 完成日期：2026年7月17日
*/

#ifndef LAS_STRUCT_H
#define LAS_STRUCT_H
#include "BasePara.h"

// LAS 文件头格式
#pragma pack(1)

typedef struct _STLasHead
{
    /*0x00*/ i1 aryFileSignature[4];                      // 文件标签
    /*0x04*/ u2 usFileSourceID;                 // 文件源 ID
    /*0x06*/ u2 usGlobalEncoding;               // 全局编码
    /*0x08*/ unsigned long ulProjectID_GUIDData1;           // 项目 ID
    /*0x0C*/ u2 usProjectID_GUIDData2;          //
    /*0x0E*/ u2 usProjectID_GUIDData3;          //
    /*0x10*/ u1 aryProjectID_GUIDData4[8];       //
    /*0x18*/ u1 ucVersionMajor;                  // 主版本号
    /*0x19*/ u1 ucVersionMinor;                  // 副版本号
    /*0x1A*/ i1 arySystemIdentifier[0x20];                // 系统标识符
    /*0x3A*/ i1 aryGeneratingSoftware[0x20];              // 生成软件
    /*0x5A*/ u2 usFileCreationDayOfYear;        // 文件创建日期
    /*0x5C*/ u2 usFileCreationYear;             // 文件创建年份
    /*0x5E*/ u2 usHeadSize;                     // 文件头大小
    /*0x60*/ unsigned long ulOffsetToPointData;             // 第一个点数据偏移
    /*0x64*/ unsigned long ulNumberOfVariableLengthRecords; // 点数据之前的变长记录数
    /*0x68*/ u1 ucPointDataFormatID;             // 点数据格式（类型）
    /*0x69*/ u2 usPointDataRecordLength;        // 单个点数据的长度
    /*0x6B*/ unsigned long ulNumberOfPointRecords;          // 所有点数量
    /*0x6F*/ unsigned long aryulNumberOfPointsByReturn[5];  // 各反射点数
    /*0x83*/ f8 dblXScaleFactor;                        // 比例因子
    /*0x8B*/ f8 dblYScaleFactor;                        //
    /*0x93*/ f8 dblZScaleFactor;                        //
    /*0x9B*/ f8 dblXOffset;                             // 偏移
    /*0xA3*/ f8 dblYOffset;                             //
    /*0xAB*/ f8 dblZOffset;                             //
    /*0xB3*/ f8 dblMaxX;                                // Las 文件中未缩放的 XYZ 的最大值与最小值
    /*0xBB*/ f8 dblMinX;                                //
    /*0xC3*/ f8 dblMaxY;                                //
    /*0xCB*/ f8 dblMinY;                                //
    /*0xD3*/ f8 dblMaxZ;                                //
    /*0xDB*/ f8 dblMinZ;                                //
} STLasHead, *PSTLasHead;

// 点数据格式：基础类型 0
typedef struct _STPointStyleBase
{
    long lX;
    long lY;
    long lZ;
    u2 usIntensity;               // 反射强度
    u1 ucbitReturnNumber      : 3; // 反射号
    u1 ucbitNumberOfReturns   : 3; // 反射数
    u1 ucbitScanDirectionFlag : 1; // 扫描方向旗标
    u1 ucbitEdgeOfFlightLine  : 1; // 航线边界旗标
    u1 usbitClassification    : 5; // 标准 ASPRS
    /*
    Classification 分类说明：
    0：create, never classified
    1：Unclassified
    2：Ground
    3：Low Vegetation
    4：Medium vegetation
    5：High Vegetation
    6：Building
    7：Low Point(noise)
    8：Water
    9：Reserved for ASPRS
    11：Reserved for ASPRS
    12：Overlap Points2
    13-31：Reserved for ASPRS
    */
    u1 usbitSyntheic          : 1; // if set then this point was created by a technique
                                              // other than LIDER collection such as digitized from
                                              // a photogrammetric stereo model or by traversing a waveform
    u1 usbitKeyPoint          : 1; // if set,this point is considered to be a model key-point
                                              // and thus generally should not be withheld in a thinning algorithm
    u1 usbitWithheld          : 1; // if set,this point should not be included in processing
    i1 cScanAngleRank;                      // 扫描角
    u1 ucUserData;                 // 用户数据
    u2 usPointSourceID;           // 点源 ID
} STPointStyleBase, *PSTPointStyleBase;

// 点数据格式：类型 1
struct STPointStyle1 : public STPointStyleBase
{
    // 在点 0 类型基础上添加 GPS 时间
    f8 dblGPSTime;
};

// 点数据格式：类型 2
struct STPointStyle2 : public STPointStyleBase
{
    // 在点 0 类型基础上添加颜色值
    u2 usRed;
    u2 usGreen;
    u2 usBlue;
};

// 点数据格式：类型 3
struct STPointStyle3 : public STPointStyleBase
{
    // 在点 0 类型基础上添加 GPS 时间
    f8 dblGPSTime;
    // 在点 0 类型基础上添加颜色值
    u2 usRed;
    u2 usGreen;
    u2 usBlue;
};

// 点数据格式：类型 4
struct STPointStyle4 : public STPointStyleBase
{
    // 在点 0 类型基础上添加 GPS 时间
    f8 dblGPSTime;
    // 在点 0 类型基础上添加波形图
    u1 ucWavePackDescriptorIndex;        // 波形数据描述器索引
    u8 ullByteOffsetToWaveformData; // 波形数据起始暗标
    unsigned long ulWaveformPacketSizeInBytes;      // 波形数据包大小
    f4 fReturnPointWaveformLocation;             // 反射点在波形中的位置
    // 计算对应波形上点的位置
    f4 fXt; //
    f4 fYt; //
    f4 fZt; //
    /*
    X = X0 + Xt;
    Y = Y0 + Yt;
    Z = Z0 + Zt;
    X0,Y0,Z0 为起始点的位置
    X，Y，Z 的单位是 Las 数据坐标系统的单位，如果坐标系统是地理坐标系，水平方向单位为度，垂直单位为米
    */
};

// 点数据格式：类型 5
struct STPointStyle5 : public STPointStyleBase
{
    // 在点 0 类型基础上添加 GPS 时间
    f8 dblGPSTime;
    // 在点 0 类型基础上添加颜色值
    u2 usRed;
    u2 usGreen;
    u2 usBlue;
    // 在点 0 类型基础上添加波形图
    u1 ucWavePackDescriptorIndex;        // 波形数据描述器索引
    u8 ullByteOffsetToWaveformData; // 波形数据起始暗标
    unsigned long ulWaveformPacketSizeInBytes;      // 波形数据包大小
    f4 fReturnPointWaveformLocation;             // 反射点在波形中的位置
    // 计算对应波形上点的位置
    f4 fXt; //
    f4 fYt; //
    f4 fZt; //
};

// 多光谱 LAS 所用点
struct STPtLasSpt : public STPointStyle3
{
    u2 usSpectrum[16]; // 与 btTypeSpectrum 中的波段索引对应
};

#pragma pack()

#endif // LAS_STRUCT_H
