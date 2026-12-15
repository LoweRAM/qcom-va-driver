// SPDX-License-Identifier: MIT
#include "internal.hpp"
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <glob.h>
#include <cerrno>

#ifndef V4L2_PIX_FMT_AV1
#define V4L2_PIX_FMT_AV1 v4l2_fourcc('A', 'V', '0', '1')
#endif

namespace irisva {
namespace {
constexpr unsigned OUTPUT = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr unsigned CAPTURE = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
int call(int fd, unsigned long command, void *p) {
    int r;
    do {
        r = ioctl(fd, command, p);
    } while (r < 0 && errno == EINTR);
    return r;
}
void checked(int fd, unsigned long command, void *p, const char *name) {
    if (call(fd, command, p) < 0)
        throw Error(VA_STATUS_ERROR_OPERATION_FAILED, std::string(name) + ": " + strerror(errno));
}
struct QueueBuffer {
    std::array<v4l2_plane, 2> planes{};
    v4l2_buffer buffer{};
    explicit QueueBuffer(unsigned type, unsigned index = 0, unsigned num_planes = 1,
                         unsigned memory = V4L2_MEMORY_MMAP) {
        buffer.type = type;
        buffer.index = index;
        buffer.memory = memory;
        buffer.length = num_planes;
        buffer.m.planes = planes.data();
    }
};
bool expired(std::chrono::steady_clock::time_point start) {
    return std::chrono::steady_clock::now() - start > std::chrono::seconds(5);
}
} // namespace
Memory::~Memory() {
    // Release device imports while their backing storage is still alive.
    vpp_registration.reset();
    vulkan_registration.reset();
    if (mapping)
        munmap(mapping, size);
    if (uv_mapping)
        munmap(uv_mapping, uv_size);
    if (fd >= 0)
        close(fd);
    if (uv_fd >= 0)
        close(uv_fd);
}
uint8_t *Memory::map() {
    if (!mapping) {
        void *p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        check(p != MAP_FAILED, "mmap DMA-BUF failed");
        mapping = p;
    }
    return static_cast<uint8_t *>(mapping);
}
std::string find_device(bool &av1) {
    std::vector<std::string> paths;
    if (const char *p = std::getenv("IRIS_VAAPI_DEVICE"))
        paths.push_back(p);
    else {
        glob_t g{};
        if (!glob("/dev/video*", 0, nullptr, &g))
            for (size_t i = 0; i < g.gl_pathc; ++i)
                paths.emplace_back(g.gl_pathv[i]);
        globfree(&g);
    }
    for (const auto &path : paths) {
        int fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        v4l2_capability cap{};
        bool match = false, has_av1 = false;
        if (!call(fd, VIDIOC_QUERYCAP, &cap)) {
            unsigned caps =
                cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
            if (caps & V4L2_CAP_VIDEO_M2M_MPLANE) {
                v4l2_fmtdesc fmt{};
                fmt.type = OUTPUT;
                while (!call(fd, VIDIOC_ENUM_FMT, &fmt)) {
                    if (fmt.pixelformat == V4L2_PIX_FMT_H264)
                        match = true;
                    if (fmt.pixelformat == V4L2_PIX_FMT_AV1)
                        has_av1 = true;
                    ++fmt.index;
                }
            }
        }
        close(fd);
        if (match) {
            av1 = has_av1;
            return path;
        }
    }
    throw Error(VA_STATUS_ERROR_OPERATION_FAILED, "no Iris stateful H264 decoder found");
}
Decoder::Decoder(const std::string &device, unsigned width, unsigned height, unsigned surfaces,
                 VAProfile profile, unsigned rt_format, int render_fd)
    : render_fd_(render_fd), width_(width), height_(height),
      preferred_pool_size_(std::min(64u, std::max(32u, surfaces + 4))),
      fourcc_(rt_format == VA_RT_FORMAT_YUV420_10 ? VA_FOURCC_P010 : VA_FOURCC_NV12),
      copier_(render_fd) {
    fd_ = open(device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    check(fd_ >= 0, "open Iris decoder");
    try {
        v4l2_event_subscription sub{};
        sub.type = V4L2_EVENT_SOURCE_CHANGE;
        checked(fd_, VIDIOC_SUBSCRIBE_EVENT, &sub, "SUBSCRIBE SOURCE_CHANGE");
        v4l2_format fmt{};
        fmt.type = OUTPUT;
        fmt.fmt.pix_mp.width = width;
        fmt.fmt.pix_mp.height = height;
        fmt.fmt.pix_mp.pixelformat = is_av1(profile)    ? V4L2_PIX_FMT_AV1
                                     : is_vp9(profile)  ? V4L2_PIX_FMT_VP9
                                     : is_hevc(profile) ? V4L2_PIX_FMT_HEVC
                                                        : V4L2_PIX_FMT_H264;
        unsigned codec = fmt.fmt.pix_mp.pixelformat;
        fmt.fmt.pix_mp.num_planes = 1;
        checked(fd_, VIDIOC_S_FMT, &fmt, "S_FMT OUTPUT");
        check(fmt.fmt.pix_mp.pixelformat == codec, "Iris does not support the requested codec");
        v4l2_control delay{};
        delay.id = V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY;
        delay.value = 0;
        if (!call(fd_, VIDIOC_S_CTRL, &delay)) {
            delay.id = V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE;
            delay.value = 1;
            call(fd_, VIDIOC_S_CTRL, &delay);
        }
        allocate(OUTPUT, 4, output_);
        unsigned type = OUTPUT;
        checked(fd_, VIDIOC_STREAMON, &type, "STREAMON OUTPUT");
        output_on_ = true;
        // Some V4L2 stateful decoders (e.g. Linlon/amvx) do not start firmware
        // until CAPTURE is also streaming, and use 2-plane CAPTURE layouts.
        v4l2_format cap_fmt{};
        cap_fmt.type = CAPTURE;
        if (call(fd_, VIDIOC_G_FMT, &cap_fmt) == 0) {
            cap_fmt.fmt.pix_mp.width = width_;
            cap_fmt.fmt.pix_mp.height = height_;
            cap_fmt.fmt.pix_mp.pixelformat =
                fourcc_ == VA_FOURCC_P010 ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
            if (call(fd_, VIDIOC_S_FMT, &cap_fmt) == 0 && cap_fmt.fmt.pix_mp.num_planes == 2)
                configure_capture();
        }
        if (const char *path = std::getenv("IRIS_VAAPI_DUMP"))
            dump_ = fopen(path, "wb");
        trace("Iris session %s %ux%u output-buffers=%zu", device.c_str(), width, height,
              output_.size());
    } catch (...) {
        close(fd_);
        fd_ = -1;
        throw;
    }
}
Decoder::~Decoder() {
    if (dump_)
        fclose(dump_);
    fail(VA_STATUS_ERROR_DECODING_ERROR);
}
void Decoder::fail(VAStatus status) {
    failure_ = status;
    if (fd_ >= 0) {
        unsigned type = OUTPUT;
        if (output_on_)
            call(fd_, VIDIOC_STREAMOFF, &type);
        type = CAPTURE;
        if (capture_on_ || probe_capture_on_)
            call(fd_, VIDIOC_STREAMOFF, &type);
        close(fd_);
        fd_ = -1;
    }
    output_on_ = capture_on_ = probe_capture_on_ = source_change_ = false;
    for (auto &[token, surface] : pending_) {
        surface->status = status;
        surface->pending = false;
    }
    pending_.clear();
    capture_.clear();
    output_.clear();
}
void Decoder::allocate(unsigned type, unsigned count, std::vector<std::shared_ptr<Memory>> &pool) {
    v4l2_requestbuffers req{};
    req.type = type;
    req.memory = V4L2_MEMORY_MMAP;
    req.count = count;
    checked(fd_, VIDIOC_REQBUFS, &req, "REQBUFS");
    check(req.count > 0 && req.count <= 64, "invalid allocated buffer count");
    for (unsigned i = 0; i < req.count; ++i) {
        unsigned nplanes = type == CAPTURE ? capture_planes_ : 1;
        QueueBuffer q(type, i, nplanes);
        checked(fd_, VIDIOC_QUERYBUF, &q.buffer, "QUERYBUF");
        auto m = std::make_shared<Memory>();
        m->origin = MemoryOrigin::Iris;
        m->index = i;
        m->size = q.planes[0].length;
        if (type == OUTPUT) {
            void *p = mmap(nullptr, m->size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
                           q.planes[0].m.mem_offset);
            check(p != MAP_FAILED, "mmap OUTPUT");
            m->mapping = p;
        } else {
            v4l2_exportbuffer exp{};
            exp.type = type;
            exp.index = i;
            exp.flags = O_CLOEXEC | O_RDWR;
            if (call(fd_, VIDIOC_EXPBUF, &exp) == 0) {
                m->fd = exp.fd;
            } else {
                check(errno == ENOTTY, "EXPBUF");
                void *p = mmap(nullptr, m->size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
                               q.planes[0].m.mem_offset);
                check(p != MAP_FAILED, "mmap CAPTURE");
                m->mapping = p;
            }
        }
        pool.push_back(m);
    }
}
void Decoder::configure_capture() {
    check(!capture_on_, "in-context dynamic resolution change not yet implemented",
          VA_STATUS_ERROR_UNIMPLEMENTED);
    if (probe_capture_on_) {
        unsigned type = CAPTURE;
        checked(fd_, VIDIOC_STREAMOFF, &type, "STREAMOFF probe CAPTURE");
        v4l2_requestbuffers req{};
        req.type = CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        req.count = 0;
        checked(fd_, VIDIOC_REQBUFS, &req, "REQBUFS 0 probe CAPTURE");
        probe_capture_on_ = false;
    }
    v4l2_format fmt{};
    fmt.type = CAPTURE;
    checked(fd_, VIDIOC_G_FMT, &fmt, "G_FMT CAPTURE");
    unsigned pixel_format = fourcc_ == VA_FOURCC_P010 ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
    if (!fmt.fmt.pix_mp.width || !fmt.fmt.pix_mp.height) {
        fmt.fmt.pix_mp.width = width_;
        fmt.fmt.pix_mp.height = height_;
    }
    fmt.fmt.pix_mp.pixelformat = pixel_format;
    checked(fd_, VIDIOC_S_FMT, &fmt, "S_FMT CAPTURE");
    check(fmt.fmt.pix_mp.pixelformat == pixel_format &&
              (fmt.fmt.pix_mp.num_planes == 1 || fmt.fmt.pix_mp.num_planes == 2),
          "unsupported CAPTURE layout");
    capture_planes_ = fmt.fmt.pix_mp.num_planes;
    v4l2_control minimum{};
    minimum.id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE;
    checked(fd_, VIDIOC_G_CTRL, &minimum, "G_CTRL minimum capture buffers");
    int min_bufs = capture_planes_ > 1 ? std::max(minimum.value, 20) : minimum.value;
    // VA clients can retain output in reference/reorder/renderer queues. Treat
    // their pool sizes as hints: at 8K, blindly reserving 32+ buffers can exhaust
    // Iris's IOVA space before STREAMON allocates the internal buffers.
    size_t total_size = fmt.fmt.pix_mp.plane_fmt[0].sizeimage +
                        (capture_planes_ > 1 ? fmt.fmt.pix_mp.plane_fmt[1].sizeimage : 0);
    unsigned count = capture_pool_size(preferred_pool_size_, min_bufs, total_size);
    trace("CAPTURE pool preferred=%u target=%u firmware-min=%d planes=%u bytes-per-buffer=%zu",
          preferred_pool_size_, count, minimum.value, capture_planes_, total_size);
    capture_plane_sizes_[0] = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    if (capture_planes_ > 1)
        capture_plane_sizes_[1] = fmt.fmt.pix_mp.plane_fmt[1].sizeimage;
    if (capture_planes_ == 1) {
        capture_memory_ = V4L2_MEMORY_MMAP;
        allocate(CAPTURE, count, capture_);
        check(capture_.size() >= count,
              "CAPTURE pool too small; apply the Iris gen2 capture-pool kernel patch",
              VA_STATUS_ERROR_ALLOCATION_FAILED);
        for (auto &m : capture_) {
            m->stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
            m->storage_height = fmt.fmt.pix_mp.height;
            m->width = fmt.fmt.pix_mp.width;
            m->height = fmt.fmt.pix_mp.height;
            m->fourcc = fourcc_;
        }
    } else {
        capture_memory_ = V4L2_MEMORY_DMABUF;
        long page_size = sysconf(_SC_PAGESIZE);
        check(page_size > 0, "cannot determine page size");
        size_t buf_size =
            (total_size + size_t(page_size) - 1) / size_t(page_size) * size_t(page_size);
        v4l2_requestbuffers req{};
        req.type = CAPTURE;
        req.memory = V4L2_MEMORY_DMABUF;
        req.count = count;
        checked(fd_, VIDIOC_REQBUFS, &req, "REQBUFS CAPTURE DMABUF");
        check(req.count > 0 && req.count <= 64, "invalid allocated buffer count");
        for (unsigned i = 0; i < req.count; ++i) {
            auto m = std::make_shared<Memory>();
            int coherent = 0;
            m->fd = irisva_msm_allocate(render_fd_, buf_size, &coherent);
            check(m->fd >= 0, "allocate CAPTURE DMA-BUF", VA_STATUS_ERROR_ALLOCATION_FAILED);
            m->origin = coherent ? MemoryOrigin::MsmCoherent : MemoryOrigin::MsmWriteCombined;
            m->index = i;
            m->size = buf_size;
            m->stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
            m->storage_height = fmt.fmt.pix_mp.height;
            size_t packed = size_t(m->stride) * m->storage_height;
            check(capture_plane_sizes_[0] >= packed, "unexpected CAPTURE plane layout");
            m->chroma_skew = unsigned(capture_plane_sizes_[0] - packed);
            m->width = fmt.fmt.pix_mp.width;
            m->height = fmt.fmt.pix_mp.height;
            m->fourcc = fourcc_;
            size_t uv_bytes =
                (capture_plane_sizes_[1] + size_t(page_size) - 1) / size_t(page_size) *
                size_t(page_size);
            int uv_coh = 0;
            m->uv_fd = irisva_msm_allocate(render_fd_, uv_bytes, &uv_coh);
            check(m->uv_fd >= 0, "allocate CAPTURE UV DMA-BUF", VA_STATUS_ERROR_ALLOCATION_FAILED);
            m->uv_size = uv_bytes;
            void *uv_p = mmap(nullptr, m->uv_size, PROT_READ | PROT_WRITE, MAP_SHARED, m->uv_fd, 0);
            check(uv_p != MAP_FAILED, "mmap CAPTURE UV DMA-BUF");
            m->uv_mapping = uv_p;
            capture_.push_back(m);
        }
    }
    unsigned type = CAPTURE;
    if (capture_planes_ == 1) {
        requeue();
        checked(fd_, VIDIOC_STREAMON, &type, "STREAMON CAPTURE");
    } else {
        // Call STREAMON before QBUF so drivers like Linlon/amvx clear
        // port->isreallocting in start_streaming before buffers are queued.
        checked(fd_, VIDIOC_STREAMON, &type, "STREAMON CAPTURE");
        requeue();
    }
    capture_on_ = true;
    source_change_ = false;
    trace("CAPTURE %ux%u pitch=%u count=%zu", fmt.fmt.pix_mp.width, fmt.fmt.pix_mp.height,
          fmt.fmt.pix_mp.plane_fmt[0].bytesperline, capture_.size());
}
void Decoder::requeue() {
    if (last_)
        return;
    for (auto &m : capture_) {
        if (!m->queued && m.use_count() == 1) {
            QueueBuffer q(CAPTURE, m->index, capture_planes_, capture_memory_);
            if (capture_planes_ == 1) {
                q.planes[0].length = m->size;
            } else {
                for (unsigned p = 0; p < capture_planes_; ++p) {
                    if (capture_memory_ == V4L2_MEMORY_DMABUF)
                        q.planes[p].m.fd = m->fd;
                    q.planes[p].length = capture_plane_sizes_[p];
                }
            }
            checked(fd_, VIDIOC_QBUF, &q.buffer, "QBUF CAPTURE");
            m->queued = true;
        }
    }
}
void Decoder::recover_picture(uint64_t token) {
    auto it = pending_.find(token);
    if (it == pending_.end())
        return; // The other queue may already have completed this picture.
    auto surface = it->second;
    surface->status = VA_STATUS_ERROR_DECODING_ERROR;
    try {
        // CAPTURE storage can still be a firmware reference. Replace only the
        // client-visible image, keeping previously exported/imported storage.
        auto memory = surface->persistent_export
                          ? surface->memory
                          : allocate_surface(render_fd_, surface->width, surface->height, fourcc_);
        check(bool(memory), "persistent surface lost its storage");
        fill_neutral_surface(*memory, surface->width, surface->height);
        surface->memory = memory;
        surface->status = VA_STATUS_SUCCESS;
        std::fprintf(stderr, "iris-vaapi: replaced damaged picture token=%llu with neutral gray\n",
                     (unsigned long long)token);
    } catch (const Error &e) {
        surface->status = e.status;
    } catch (const std::bad_alloc &) {
        surface->status = VA_STATUS_ERROR_ALLOCATION_FAILED;
    }
    surface->pending = false;
    pending_.erase(it);
    trace("completed damaged token=%llu status=%#x", (unsigned long long)token,
          unsigned(surface->status));
}
void Decoder::pump(int timeout_ms) {
    check(failure_ == VA_STATUS_SUCCESS, "decoder session has failed", failure_);
    requeue();
    if (timeout_ms) {
        pollfd p{fd_, POLLIN | POLLPRI | POLLOUT, 0};
        int ret;
        do {
            ret = poll(&p, 1, timeout_ms);
        } while (ret < 0 && errno == EINTR);
        check(ret >= 0 && !(p.revents & POLLNVAL), "poll Iris failed");
    }
    for (;;) {
        v4l2_event event{};
        if (call(fd_, VIDIOC_DQEVENT, &event) < 0) {
            check(errno == EAGAIN || errno == ENOENT, "DQEVENT failed");
            break;
        }
        if (event.type == V4L2_EVENT_SOURCE_CHANGE) {
            if (capture_on_) {
                v4l2_format fmt{};
                fmt.type = CAPTURE;
                if (call(fd_, VIDIOC_G_FMT, &fmt) == 0 && !capture_.empty() &&
                    fmt.fmt.pix_mp.width == capture_[0]->width &&
                    fmt.fmt.pix_mp.height == capture_[0]->height)
                    continue;
            }
            source_change_ = true;
        }
    }
    if (source_change_ && !capture_on_) {
        try {
            configure_capture();
        } catch (const Error &e) {
            // STREAMON failure can leave the kernel session unusable. Close it
            // and complete pending surfaces instead of retrying S_FMT forever.
            fail(e.status);
            throw;
        } catch (...) {
            fail(VA_STATUS_ERROR_ALLOCATION_FAILED);
            throw;
        }
    }
    for (;;) {
        QueueBuffer q(OUTPUT);
        if (call(fd_, VIDIOC_DQBUF, &q.buffer) < 0) {
            check(errno == EAGAIN, "DQBUF OUTPUT failed");
            break;
        }
        check(q.buffer.index < output_.size(), "invalid OUTPUT index");
        output_[q.buffer.index]->queued = false;
        if (q.buffer.flags & V4L2_BUF_FLAG_ERROR) {
            uint64_t token =
                uint64_t(q.buffer.timestamp.tv_sec) * 1000000 + q.buffer.timestamp.tv_usec;
            recover_picture(token);
        }
    }
    if (!capture_on_ || last_)
        return;
    for (;;) {
        QueueBuffer q(CAPTURE, 0, capture_planes_, capture_memory_);
        if (call(fd_, VIDIOC_DQBUF, &q.buffer) < 0) {
            check(errno == EAGAIN || errno == EPIPE, "DQBUF CAPTURE failed");
            break;
        }
        check(q.buffer.index < capture_.size(), "invalid CAPTURE index");
        auto &m = capture_[q.buffer.index];
        m->queued = false;
        trace("CAPTURE index=%u used=%u offset=%u ts=%lld:%lld flags=%x", q.buffer.index,
              q.planes[0].bytesused, q.planes[0].data_offset, (long long)q.buffer.timestamp.tv_sec,
              (long long)q.buffer.timestamp.tv_usec, q.buffer.flags);
        uint64_t token = uint64_t(q.buffer.timestamp.tv_sec) * 1000000 + q.buffer.timestamp.tv_usec;
        if (q.buffer.flags & V4L2_BUF_FLAG_ERROR) {
            // An empty error buffer still completes the picture identified by
            // its timestamp. Older kernels clear it; do not guess that frame.
            recover_picture(token);
        } else if (q.planes[0].bytesused > q.planes[0].data_offset) {
            auto it = pending_.find(token);
            check(token && token < next_token_, "unmatched CAPTURE timestamp",
                  VA_STATUS_ERROR_DECODING_ERROR);
            if (it == pending_.end()) {
                // OUTPUT may have reported an error before CAPTURE returned.
                trace("discarding completed token=%llu", (unsigned long long)token);
            } else {
                auto surface = it->second;
                m->data_offset = q.planes[0].data_offset;
                if (m->uv_mapping)
                    std::memcpy(m->uv_mapping, m->map() + m->chroma(),
                                std::min(m->uv_size, m->size - m->chroma()));
                surface->status = VA_STATUS_SUCCESS;
                if (surface->persistent_export) {
                    // Keep the fd/offset/pitch which the client already imported.
                    // CAPTURE selection is owned by the stateful decoder, not VA.
                    try {
                        check(bool(surface->memory), "persistent export lost its storage");
                        copier_.copy(surface->memory, m, surface->width, surface->height);
                    } catch (const Error &e) {
                        surface->status = e.status;
                        surface->pending = false;
                        pending_.erase(it);
                        throw;
                    }
                } else {
                    surface->memory = m;
                }
                surface->pending = false;
                trace("decoded token=%llu capture=%u flags=%x", (unsigned long long)token,
                      q.buffer.index, q.buffer.flags);
                pending_.erase(it);
            }
        }
        if (q.buffer.flags & V4L2_BUF_FLAG_LAST) {
            last_ = true;
            break;
        }
    }
    check(!source_change_, "in-context dynamic resolution change not yet implemented",
          VA_STATUS_ERROR_UNIMPLEMENTED);
}
void Decoder::submit(const std::vector<uint8_t> &bytes, const std::shared_ptr<Surface> &surface) {
    std::lock_guard<std::mutex> lock(mutex_);
    // VLC allocates its renderer pool before creating the FFmpeg context,
    // which can pass zero render targets to VA. Preserve the allocation hint
    // on each surface as a preference, subject to the CAPTURE memory budget.
    if (!capture_on_)
        preferred_pool_size_ =
            std::min(64u, std::max(preferred_pool_size_, surface->allocation_count + 4));
    pump(0);
    auto start = std::chrono::steady_clock::now();
    std::shared_ptr<Memory> slot;
    while (!slot) {
        for (auto &m : output_)
            if (!m->queued) {
                slot = m;
                break;
            }
        if (slot)
            break;
        check(!expired(start), "OUTPUT queue timeout", VA_STATUS_ERROR_TIMEDOUT);
        pump(20);
    }
    check(!bytes.empty() && bytes.size() <= slot->size, "compressed picture too large",
          VA_STATUS_ERROR_INVALID_BUFFER);
    std::memcpy(slot->mapping, bytes.data(), bytes.size());
    if (dump_) {
        fwrite(bytes.data(), 1, bytes.size(), dump_);
        fflush(dump_);
    }
    uint64_t token = next_token_;
    QueueBuffer q(OUTPUT, slot->index);
    q.planes[0].bytesused = bytes.size();
    q.planes[0].length = slot->size;
    q.buffer.flags = V4L2_BUF_FLAG_KEYFRAME;
    q.buffer.timestamp.tv_sec = token / 1000000;
    q.buffer.timestamp.tv_usec = token % 1000000;
    checked(fd_, VIDIOC_QBUF, &q.buffer, "QBUF OUTPUT");
    ++next_token_;
    slot->queued = true;
    surface->pending = true;
    surface->token = token;
    surface->status = VA_STATUS_SUCCESS;
    pending_[token] = surface;
    trace("submit token=%llu bytes=%zu", (unsigned long long)token, bytes.size());
    if (!capture_on_) {
        try {
            while (!capture_on_) {
                check(!expired(start), "initial SOURCE_CHANGE timeout", VA_STATUS_ERROR_TIMEDOUT);
                pump(20);
            }
        } catch (const Error &e) {
            fail(e.status);
            throw;
        }
    }
}
void Decoder::refresh() {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (lock.owns_lock() && failure_ == VA_STATUS_SUCCESS)
        pump(0);
}
void Decoder::finish() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failure_ != VA_STATUS_SUCCESS)
        return;
    auto start = std::chrono::steady_clock::now();
    while (!pending_.empty()) {
        check(!expired(start), "pending pictures at context destruction", VA_STATUS_ERROR_TIMEDOUT);
        pump(20);
    }
}
void Decoder::sync(const std::shared_ptr<Surface> &surface) {
    std::unique_lock<std::mutex> lock(mutex_);
    pump(0);
    auto start = std::chrono::steady_clock::now();
    while (surface->pending) {
        if (expired(start)) {
            unsigned queued = 0, retained = 0;
            for (auto &m : capture_) {
                queued += m->queued;
                retained += m.use_count() > 1;
            }
            trace("sync timeout token=%llu pending=%zu capture=%zu queued=%u retained=%u",
                  (unsigned long long)surface->token, pending_.size(), capture_.size(), queued,
                  retained);
            throw Error(VA_STATUS_ERROR_TIMEDOUT, "surface sync timeout");
        }
        // Decode-order output makes each submitted picture independently
        // synchronizable. Never issue STOP based on an idle-time heuristic:
        // vaSyncSurface is not an end-of-stream notification.
        lock.unlock();
        pollfd p{fd_, POLLIN | POLLPRI, 0};
        poll(&p, 1, 10);
        lock.lock();
        pump(0);
        check(!last_ || !surface->pending, "surface missing at LAST",
              VA_STATUS_ERROR_DECODING_ERROR);
    }
    if (surface->status != VA_STATUS_SUCCESS)
        throw Error(surface->status, "surface decode failed");
}
} // namespace irisva
