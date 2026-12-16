ENTRY(ds4_report_with_motion)
SECTIONS
{
  . = patch_base;
  .text : {
    *(.text .text.*)
    *(.rodata .rodata.*)
    . = ALIGN(4);
  }
  .motion_state motion_state_base (NOLOAD) : {
    *(.motion_state)
  }
  .pairing_state (motion_state_base + 0x400) (NOLOAD) : {
    *(.pairing_state)
  }
  /DISCARD/ : {
    *(.ARM.exidx*)
    *(.ARM.extab*)
    *(.comment)
    *(.note*)
    *(.data*)
    *(.bss*)
  }
}
