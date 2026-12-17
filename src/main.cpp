/*
* Copyright (c) 2026, 武汉际上导航科技有限公司
* All rights reserved.
*
* 文件名称：main.cpp
* 文件标识：见 readme.md
* 摘    要：程序入口。控制台代码页设置、日志、命令行解析与运行方式的选择都在 CProgram::Main 里。
*
* 当前版本：1.0
* 作    者：wusha
* 完成日期：2026年11月27日
*/

#include "Program.h"

int main(int argc, char* argv[])
{
    return static_cast<int>(CProgram::Main(argc, argv));
}
