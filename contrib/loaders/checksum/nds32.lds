/* SPDX-License-Identifier: GPL-2.0-or-later */

ENTRY(_start)
SECTIONS
{
	. = LOAD_ADDRESS;
	.text : { *(.entry) *(.text*) }
	/DISCARD/ : { *(.comment) *(.note*) }
	ASSERT(SIZEOF(.text) == . - LOAD_ADDRESS, "unexpected sections")
}
