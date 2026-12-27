/* Minimal newlib stubs. Only vsnprintf is used (status texts); its float formatting allocates,
 * so _sbrk hands out a fixed pool. Nothing here does I/O. Only the fast thread formats text,
 * so newlib's malloc is not shared between threads. */
#include <errno.h>
#include <stddef.h>
#include <sys/stat.h>
#include <sys/types.h>

#define HEAP_SIZE (16 * 1024)
static unsigned char heap[HEAP_SIZE] __attribute__((aligned(8)));
static size_t heap_used;

void *_sbrk(ptrdiff_t incr)
{
    if (incr < 0 || heap_used + (size_t)incr > HEAP_SIZE) { errno = ENOMEM; return (void *)-1; }
    void *p = &heap[heap_used];
    heap_used += (size_t)incr;
    return p;
}

int _close(int fd) { (void)fd; return -1; }
int _fstat(int fd, struct stat *st) { (void)fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd) { (void)fd; return 1; }
int _lseek(int fd, int off, int dir) { (void)fd; (void)off; (void)dir; return 0; }
int _read(int fd, char *p, int n) { (void)fd; (void)p; (void)n; return 0; }
int _write(int fd, const char *p, int n) { (void)fd; (void)p; return n; }
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int status) { (void)status; for (;;) { } }
