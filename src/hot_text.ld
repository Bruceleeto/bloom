/* Linker section ordering (ld --section-ordering-file): keep these hot functions together.
 * KOS's startup code stays first so the image still starts at 0x8c010000. */
.text : {
  *_kos_startup.o(.text)
  *(.text.gpuchain)
  *(.text.gpuhot)
  *(.text.fasttex)
  *(.text.gpucold)
  *(.text.gtehot)
}

/* The renderer's hot data, at a fixed place in the data cache: see HOT_DATA in pvr.c. */
.data : {
  KEEP(*(.data.gpuhot1))
  *(.data.gpuhot2)
  KEEP(*(.data.gpuhot3))
  *(.data.gpuhot4)
}
