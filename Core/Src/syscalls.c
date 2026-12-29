/*
 * Minimal newlib syscalls for the arm-none-eabi-gcc build.
 * Keil/ARMCC compiles this file as an empty translation unit.
 */

#ifdef __GNUC__

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

extern int __io_putchar(int ch);
extern char end __asm__("end");
extern char _estack[];

int _close(int file)
{
    (void)file;
    return -1;
}

int _fstat(int file, struct stat *st)
{
    (void)file;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int file)
{
    (void)file;
    return 1;
}

off_t _lseek(int file, off_t offset, int whence)
{
    (void)file;
    (void)offset;
    (void)whence;
    return 0;
}

ssize_t _read(int file, void *ptr, size_t len)
{
    (void)file;
    (void)ptr;
    (void)len;
    return 0;
}

ssize_t _write(int file, const void *ptr, size_t len)
{
    const unsigned char *data = (const unsigned char *)ptr;
    size_t i;

    (void)file;
    for (i = 0; i < len; i++) {
        __io_putchar(data[i]);
    }
    return (ssize_t)len;
}

void *_sbrk(ptrdiff_t incr)
{
    static char *heap_end;
    char *previous;
    char *stack_limit = (char *)((uintptr_t)_estack - 0x400U);

    if (heap_end == NULL) {
        heap_end = &end;
    }
    previous = heap_end;
    if (heap_end + incr > stack_limit) {
        errno = ENOMEM;
        return (void *)-1;
    }
    heap_end += incr;
    return previous;
}

#endif /* __GNUC__ */
