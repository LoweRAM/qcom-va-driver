#include <errno.h>
#include <stdint.h>

int irisva_msm_allocate(int drm_fd, uint64_t size, int *coherent) {
    (void)drm_fd;
    (void)size;
    if (coherent)
        *coherent = 0;
    errno = ENOTSUP;
    return -1;
}

int irisva_msm_allocate_coherent(int drm_fd, uint64_t size) {
    (void)drm_fd;
    (void)size;
    errno = ENOTSUP;
    return -1;
}
