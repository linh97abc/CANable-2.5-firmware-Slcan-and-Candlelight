/* The same layout as the linker script of the C firmware in STM32/.
   The last 2 kB of the first 128 kB stay free, they are the default for the user data in flash. */
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 126K
    RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
