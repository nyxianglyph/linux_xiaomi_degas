/* SPDX-License-Identifier: GPL-2.0-only */
/* Board DTB that replaces LK's FDT; kept in permanent rodata. */
.section .rodata, "a"
.balign 8
.global __lk_board_dtb_start
.global __lk_board_dtb_end
__lk_board_dtb_start:
.incbin LK_BOARD_DTB
__lk_board_dtb_end:
