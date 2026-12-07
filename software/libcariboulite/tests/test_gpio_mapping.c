/* Exercise the real mapper with simulated MMIO. No devices are opened. */
#include <assert.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/types.h>

void start_mmap(int access);
static uint32_t registers[7][1024];
static unsigned mapped;
static int privileged;

int test_open(const char *path, int flags, ...)
{
    assert(strcmp(path, privileged ? "/dev/mem" : "/dev/gpiomem") == 0);
    assert((flags & O_RDWR) && (flags & O_SYNC));
    return 42;
}
int test_close(int fd) { assert(fd == 42); return 0; }
void *test_mmap(void *address, size_t length, int prot, int flags, int fd, off_t offset)
{
    (void)offset;
    assert(!address && length == 4096 && prot == (PROT_READ | PROT_WRITE));
    assert(flags == MAP_SHARED && fd == 42 && mapped < 7);
    unsigned index = privileged ? mapped : 0; /* gpiomem ignores offset. */
    ++mapped;
    return registers[index];
}

int main(void)
{
    for (privileged = 0; privileged <= 1; ++privileged) {
        for (unsigned bank = 0; bank < 7; ++bank)
            for (unsigned word = 0; word < 1024; ++word)
                registers[bank][word] = 0xa5a50024U + bank + word;
        mapped = 0;
        start_mmap(privileged);
        assert(mapped == 7);
        for (unsigned bank = 0; bank < 7; ++bank)
            for (unsigned word = 0; word < 1024; ++word)
                assert(registers[bank][word] == 0xa5a50024U + bank + word);
    }
    puts("GPIO mapping preserves all existing MMIO registers and I2C pin modes");
    return 0;
}
