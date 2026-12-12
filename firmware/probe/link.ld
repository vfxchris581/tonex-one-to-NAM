/* RAM-only image for NXP SDP boot. IVT (built by build.py) sits at 0x20220000,
 * code starts at 0x20220040. Stack top 0x2023FF00, mailbox 0x20240000. */
MEMORY {
  OCRAM (rwx) : ORIGIN = 0x20220040, LENGTH = 0x1DEC0
}
ENTRY(probe_entry)
SECTIONS {
  .text : {
    KEEP(*(.text.entry))
    *(.text*)
    *(.rodata*)
    . = ALIGN(4);
  } > OCRAM
  .data : { *(.data*) . = ALIGN(4); } > OCRAM
  .bss (NOLOAD) : {
    __bss_start = .;
    *(.bss*) *(COMMON)
    . = ALIGN(4);
    __bss_end = .;
  } > OCRAM
  /DISCARD/ : { *(.ARM.exidx*) *(.comment) }
}
