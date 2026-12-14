// SPDX-License-Identifier: MIT
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <linux/dma-heap.h>

static int alloc_dma_heap(uint64_t size) {
    int heap = open("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC);
    if (heap < 0)
        return -1;

    struct dma_heap_allocation_data data = {
        .len = size,
        .fd_flags = O_RDWR | O_CLOEXEC,
    };
    int ret = ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &data);
    int saved = errno;
    close(heap);
    if (ret < 0) {
        errno = saved;
        return -1;
    }
    return (int)data.fd;
}

int irisva_msm_allocate(int drm_fd, uint64_t size, int *coherent) {
    (void)drm_fd;
    if (coherent)
        *coherent = 0;
    return alloc_dma_heap(size);
}

int irisva_msm_allocate_coherent(int drm_fd, uint64_t size) {
    (void)drm_fd;
    return alloc_dma_heap(size);
}
