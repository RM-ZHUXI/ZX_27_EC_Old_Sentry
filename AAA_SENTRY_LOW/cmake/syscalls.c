/* CMake migration: GNU newlib uses POSIX-like syscalls instead of the Arm
 * runtime hooks in Core/Src/retarget.c, so this file is GCC-build-only. */
#include "stm32f4xx_hal.h"

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>

extern UART_HandleTypeDef huart1;
extern uint8_t __HeapBase;
extern uint8_t __HeapLimit;

/* CMake migration: preserve Keil's stdout behavior by transmitting through
 * USART1 with the same 10 ms per-byte timeout. */
int _write(int file, const char *data, int length)
{
    (void)file;

    for (int index = 0; index < length; ++index)
    {
        if (HAL_UART_Transmit(&huart1, (uint8_t *)&data[index], 1U, 10U) != HAL_OK)
        {
            errno = EIO;
            return index > 0 ? index : -1;
        }
    }

    return length;
}

/* CMake migration: back malloc/new with the Keil-equivalent 0x1500-byte heap;
 * refusing growth past __HeapLimit prevents collision with reserved stack RAM. */
void *_sbrk(ptrdiff_t increment)
{
    static uint8_t *heap_end;
    uint8_t *previous_end;

    if (heap_end == NULL)
    {
        heap_end = &__HeapBase;
    }

    previous_end = heap_end;
    if ((increment > 0 && (size_t)increment > (size_t)(&__HeapLimit - heap_end)) ||
        (increment < 0 && (size_t)(-increment) > (size_t)(heap_end - &__HeapBase)))
    {
        errno = ENOMEM;
        return (void *)-1;
    }

    heap_end += increment;
    return previous_end;
}

/* CMake migration: identify stdout/stderr as character devices for newlib. */
int _fstat(int file, struct stat *status)
{
    (void)file;
    status->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int file)
{
    (void)file;
    return 1;
}

int _close(int file)
{
    (void)file;
    errno = EBADF;
    return -1;
}

off_t _lseek(int file, off_t offset, int direction)
{
    (void)file;
    (void)offset;
    (void)direction;
    return 0;
}

int _read(int file, char *data, int length)
{
    (void)file;
    (void)data;
    (void)length;
    errno = ENOSYS;
    return -1;
}

/* CMake migration: provide deterministic bare-metal signal-process stubs so
 * newlib does not pull warning-only nosys implementations into the link. */
int _getpid(void)
{
    return 1;
}

int _kill(int process_id, int signal)
{
    (void)process_id;
    (void)signal;
    errno = EINVAL;
    return -1;
}

/* CMake migration: this MCU has no configured entropy source; fail explicitly
 * instead of returning predictable bytes as cryptographic randomness. */
int _getentropy(void *buffer, size_t length)
{
    (void)buffer;
    (void)length;
    errno = ENOSYS;
    return -1;
}

/* CMake migration: match the Keil _sys_exit hook by halting indefinitely. */
__attribute__((noreturn)) void _exit(int status)
{
    (void)status;
    while (1)
    {
    }
}
