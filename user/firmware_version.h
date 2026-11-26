/*!
    \file    firmware_version.h
    \brief   输出固件版本配置

    \note    需要发布新固件时，只修改下面的 FW_VERSION。
             格式为 0xYYMMDDVV：
               YY = 年，MM = 月，DD = 日，VV = 当日版本号。
             例如 0x26101002 表示 2026-10-10 第 02 版。

             该值会显示在启动日志中，并通过 Modbus
             0x30（高16位）和 0x31（低16位）寄存器输出。
*/

#ifndef FIRMWARE_VERSION_H
#define FIRMWARE_VERSION_H

/* 手动修改固件版本：0xYYMMDDVV */
#define FW_VERSION              0x26101002UL

#endif /* FIRMWARE_VERSION_H */
