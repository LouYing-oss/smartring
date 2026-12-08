/**************************************************************************//**
 * @file     core_cm3.c
 * @brief    CMSIS Cortex-M3 Core Peripheral Access Layer Source File
 * @version  本工程适配版
 *
 * @note    原文件为 CMSIS V1.30，其中 __CC_ARM 分支存放的是 GCC 语法的
 *          内联汇编（"=r"(result) 形式），MDK5 的 ARMCC 5 无法解析该语法，
 *          编译 core_cm3.c 时编译器直接崩溃，导致 Output 目录下不生成
 *          core_cm3.o，链接报 L6002U: Could not open file ..\..\output\core_cm3.o。
 *
 *          ARMCC 5（__ARMCC_VERSION >= 400000）下，核心寄存器访问函数
 *          （__get_PSP / __set_MSP / __REV / __LDREXW 等）已由 core_cm3.h
 *          以 static __INLINE 形式提供实现，因此本文件无需再定义这些函数，
 *          保留为空编译单元即可（与官方 CMSIS V1.30 的 AC5 分支设计一致）。
 *
 *          原文件已备份为 core_cm3.c.orig。
 ******************************************************************************/

#include <stdint.h>

/* ARMCC 5：核心寄存器访问函数由 core_cm3.h 的 static __INLINE 版本提供，
   本编译单元保持为空，不产生任何符号，避免重复定义与编译器崩溃。 */

#if defined ( __CC_ARM )

  /* 空 */

#elif defined ( __ICCARM__ )

  /* IAR 版本实现见 core_cm3.c.orig */

#elif defined ( __GNUC__ )

  /* GCC 版本实现见 core_cm3.c.orig */

#endif

/*********************************** END OF FILE ******************************/
