/*
 * MemBrowse `limits` script for the PyPortal (SAMD51J20A: 1 MB flash,
 * 256 KB RAM).
 *
 * The Adafruit SAMD core's variants/pyportal_m4 flash_with_bootloader.ld is a
 * copy of the J19 metro_m4 script (512 KB flash, 192 KB RAM), so utilization
 * against it is overstated. MemBrowse still assigns sections using the core
 * script and only takes each region's LENGTH from here. ORIGINs must match the
 * core script or the analysis fails.
 */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00000000+0x4000, LENGTH = 0x100000-0x4000 /* First 16KB used by bootloader */
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x40000
}
