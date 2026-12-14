// SPDX-License-Identifier: MIT
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <drm/drm.h>
#include <drm/drm_mode.h>
#include <linux/dma-heap.h>

struct pvr_create_bo_args {
    uint64_t size;
    uint32_t handle;
    uint32_t pad;
    uint64_t flags;
};
#define PVR_IOCTL_CREATE_BO DRM_IOWR(DRM_COMMAND_BASE + 0x01, struct pvr_create_bo_args)
#define DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS (1ULL << 2)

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

static int alloc_pvr_bo(int drm_fd, uint64_t size) {
    if (drm_fd < 0)
        return -1;

    struct pvr_create_bo_args args = {
        .size = size,
        .flags = DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS,
    };
    if (ioctl(drm_fd, PVR_IOCTL_CREATE_BO, &args) < 0)
        return -1;

    struct drm_prime_handle prime = {
        .handle = args.handle,
        .flags = DRM_CLOEXEC | DRM_RDWR,
        .fd = -1,
    };
    int ret = ioctl(drm_fd, DRM_IOCTL_PRIME_HANDLE_TO_FD, &prime);
    int saved = errno;

    struct drm_gem_close close_args = { .handle = args.handle };
    ioctl(drm_fd, DRM_IOCTL_GEM_CLOSE, &close_args);

    if (ret < 0) {
        errno = saved;
        return -1;
    }
    return prime.fd;
}

static int alloc_drm_dumb(int drm_fd, uint64_t size) {
    if (drm_fd < 0)
        return -1;

    uint32_t width = 4096;
    uint32_t height = (uint32_t)((size + width - 1) / width);
    if (height == 0)
        height = 1;

    struct drm_mode_create_dumb create = {
        .height = height,
        .width = width,
        .bpp = 8,
    };
    if (ioctl(drm_fd, DRM_IOCTL_MODE_CREATE_DUMB, &create) < 0)
        return -1;

    struct drm_prime_handle prime = {
        .handle = create.handle,
        .flags = DRM_CLOEXEC | DRM_RDWR,
        .fd = -1,
    };
    int ret = ioctl(drm_fd, DRM_IOCTL_PRIME_HANDLE_TO_FD, &prime);
    int saved = errno;

    struct drm_mode_destroy_dumb destroy = { .handle = create.handle };
    ioctl(drm_fd, DRM_IOCTL_MODE_DESTROY_DUMB, &destroy);

    if (ret < 0) {
        errno = saved;
        return -1;
    }
    return prime.fd;
}

int irisva_msm_allocate(int drm_fd, uint64_t size, int *coherent) {
    if (coherent)
        *coherent = 0;
    int fd = alloc_dma_heap(size);
    if (fd >= 0)
        return fd;
    fd = alloc_pvr_bo(drm_fd, size);
    if (fd >= 0)
        return fd;
    return alloc_drm_dumb(drm_fd, size);
}

int irisva_msm_allocate_coherent(int drm_fd, uint64_t size) {
    int fd = alloc_dma_heap(size);
    if (fd >= 0)
        return fd;
    fd = alloc_pvr_bo(drm_fd, size);
    if (fd >= 0)
        return fd;
    return alloc_drm_dumb(drm_fd, size);
}
