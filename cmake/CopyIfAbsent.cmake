# 文件存在且内容相同则不动作；目标不存在时拷贝；否则内容不同也不覆盖（保护 exe 目录里手工改过的配置）
# 用法：cmake -DCFG_SRC=<源文件> -DCFG_DST=<目标文件> -P CopyIfAbsent.cmake
if(NOT DEFINED CFG_SRC OR NOT DEFINED CFG_DST)
    message(FATAL_ERROR "CopyIfAbsent.cmake 需要 CFG_SRC 与 CFG_DST")
endif()

if(NOT EXISTS "${CFG_DST}")
    if(NOT EXISTS "${CFG_SRC}")
        message(WARNING "示例配置不存在，跳过拷贝: ${CFG_SRC}")
    else()
        file(COPY_FILE "${CFG_SRC}" "${CFG_DST}")
    endif()
endif()
