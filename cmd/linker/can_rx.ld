/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * CAN RX 接收分发链接段 — 收集 CAN_RX_HANDLER(USER_RX_CAN0/1, ...)
 */

SECTION_PROLOGUE(.can_rx0,,)
{
    __can_rx0_start = .;
    KEEP(*(.can_rx0))
    __can_rx0_end = .;
} GROUP_LINK_IN(ROMABLE_REGION)

SECTION_PROLOGUE(.can_rx1,,)
{
    __can_rx1_start = .;
    KEEP(*(.can_rx1))
    __can_rx1_end = .;
} GROUP_LINK_IN(ROMABLE_REGION)

SECTION_PROLOGUE(.can_rx2,,)
{
    __can_rx2_start = .;
    KEEP(*(.can_rx2))
    __can_rx2_end = .;
} GROUP_LINK_IN(ROMABLE_REGION)

SECTION_PROLOGUE(.can_rx3,,)
{
    __can_rx3_start = .;
    KEEP(*(.can_rx3))
    __can_rx3_end = .;
} GROUP_LINK_IN(ROMABLE_REGION)
