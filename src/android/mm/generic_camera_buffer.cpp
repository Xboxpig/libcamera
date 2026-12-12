/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Generic Android frame buffer backend
 */

#include "../camera_buffer.h"

#include <stdint.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/mapped_framebuffer.h"

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

namespace {

/*
 * TB8703N (SPEC-CAMERA-02 C4): the vendor gralloc on this device is minigbm
 * (gralloc.msm8953.so + mapper@4.0), whose buffer_handle_t is the
 * cros_gralloc_handle below (verbatim layout from the LineageOS tree,
 * external/minigbm/cros_gralloc/cros_gralloc_handle.h).  Parsing it gives
 * the exact per-plane stride/offset/size, which the generic "assume packed
 * natural strides" heuristic gets wrong (e.g. NV12 luma stride is aligned
 * to 128 on msm).
 */
constexpr uint32_t kCrosGrallocMagic = 0xABCDDCBA;
constexpr unsigned int kCrosMaxPlanes = 4;
constexpr unsigned int kCrosMaxFds = kCrosMaxPlanes + 1;

struct CrosGrallocHandle {
	native_handle_t base;
	int32_t fds[kCrosMaxFds];
	uint32_t strides[kCrosMaxPlanes];
	uint32_t offsets[kCrosMaxPlanes];
	uint32_t sizes[kCrosMaxPlanes];
	uint32_t id;
	uint32_t width;
	uint32_t height;
	uint32_t format; /* DRM format */
	uint32_t tiling;
	uint64_t format_modifier;
	uint64_t use_flags;
	uint32_t magic;
	uint32_t pixel_stride;
	int32_t droid_format;
	int64_t usage;
	uint32_t num_planes;
	uint64_t reserved_region_size;
	uint64_t total_size;
} __attribute__((packed));

const CrosGrallocHandle *crosGrallocHandle(buffer_handle_t handle)
{
	constexpr size_t dataInts =
		(sizeof(CrosGrallocHandle) - sizeof(native_handle_t)) /
		sizeof(int);

	if (static_cast<size_t>(handle->numFds) +
	    static_cast<size_t>(handle->numInts) != dataInts)
		return nullptr;

	const auto *cros = reinterpret_cast<const CrosGrallocHandle *>(handle);
	if (cros->magic != kCrosGrallocMagic)
		return nullptr;

	if (cros->num_planes < 1 || cros->num_planes > kCrosMaxPlanes)
		return nullptr;

	return cros;
}

} /* namespace */

class CameraBuffer::Private : public Extensible::Private,
			      public MappedBuffer
{
	LIBCAMERA_DECLARE_PUBLIC(CameraBuffer)

public:
	Private(CameraBuffer *cameraBuffer, buffer_handle_t camera3Buffer,
		PixelFormat pixelFormat, const Size &size, int flags);
	~Private();

	unsigned int numPlanes() const;

	Span<uint8_t> plane(unsigned int plane);

	unsigned int stride(unsigned int plane) const;
	unsigned int offset(unsigned int plane) const;
	unsigned int size(unsigned int plane) const;

	size_t jpegBufferSize(size_t maxJpegBufferSize) const;

private:
	struct PlaneInfo {
		unsigned int stride;
		unsigned int offset;
		unsigned int size;
	};

	void map();

	int fd_;
	int flags_;
	off_t bufferLength_;
	bool mapped_;
	std::vector<PlaneInfo> planeInfo_;
};

CameraBuffer::Private::Private([[maybe_unused]] CameraBuffer *cameraBuffer,
			       buffer_handle_t camera3Buffer,
			       PixelFormat pixelFormat,
			       const Size &size, int flags)
	: fd_(-1), flags_(flags), bufferLength_(-1), mapped_(false)
{
	error_ = 0;

	const auto &info = PixelFormatInfo::info(pixelFormat);
	if (!info.isValid()) {
		error_ = -EINVAL;
		LOG(HAL, Error) << "Invalid pixel format: " << pixelFormat;
		return;
	}

	/*
	 * Fast path: minigbm cros_gralloc handle with authoritative per-plane
	 * layout.  All planes of a minigbm buffer share one BO (the fds are
	 * dups of the same dmabuf); verify that with fstat and map the buffer
	 * through the first fd.
	 */
	const CrosGrallocHandle *cros = crosGrallocHandle(camera3Buffer);
	if (cros) {
		struct stat st0;
		bool sameBuffer = fstat(cros->fds[0], &st0) == 0;
		for (uint32_t i = 1; sameBuffer && i < cros->num_planes; i++) {
			struct stat st;
			sameBuffer = fstat(cros->fds[i], &st) == 0 &&
				     st.st_ino == st0.st_ino &&
				     st.st_dev == st0.st_dev;
		}

		if (sameBuffer) {
			fd_ = cros->fds[0];
			bufferLength_ = lseek(fd_, 0, SEEK_END);
			if (bufferLength_ < 0) {
				error_ = -errno;
				LOG(HAL, Error) << "Failed to get buffer length";
				return;
			}

			planeInfo_.resize(cros->num_planes);
			for (uint32_t i = 0; i < cros->num_planes; i++) {
				planeInfo_[i].stride = cros->strides[i];
				planeInfo_[i].offset = cros->offsets[i];
				planeInfo_[i].size = cros->sizes[i];

				if (bufferLength_ <
				    off_t(cros->offsets[i]) + off_t(cros->sizes[i])) {
					error_ = -EINVAL;
					LOG(HAL, Error)
						<< "Plane " << i << " out of buffer:"
						<< " offset=" << cros->offsets[i]
						<< " size=" << cros->sizes[i]
						<< " length=" << bufferLength_;
					return;
				}
			}

			return;
		}

		LOG(HAL, Error) << "cros_gralloc buffer with per-plane BOs "
				   "is not supported";
		error_ = -EINVAL;
		return;
	}

	/*
	 * As Android doesn't offer an API to query buffer layouts, assume for
	 * now that the buffer is backed by a single dmabuf, with planes being
	 * stored contiguously.
	 */
	for (int i = 0; i < camera3Buffer->numFds; i++) {
		if (camera3Buffer->data[i] == -1 || camera3Buffer->data[i] == fd_)
			continue;

		if (fd_ != -1) {
			error_ = -EINVAL;
			LOG(HAL, Error) << "Discontiguous planes are not supported";
			return;
		}

		fd_ = camera3Buffer->data[i];
	}

	if (fd_ == -1) {
		error_ = -EINVAL;
		LOG(HAL, Error) << "No valid file descriptor";
		return;
	}

	bufferLength_ = lseek(fd_, 0, SEEK_END);
	if (bufferLength_ < 0) {
		error_ = -errno;
		LOG(HAL, Error) << "Failed to get buffer length";
		return;
	}

	const unsigned int numPlanes = info.numPlanes();
	planeInfo_.resize(numPlanes);

	unsigned int offset = 0;
	for (unsigned int i = 0; i < numPlanes; ++i) {
		const unsigned int planeSize = info.planeSize(size, i);

		planeInfo_[i].stride = info.stride(size.width, i, 1u);
		planeInfo_[i].offset = offset;
		planeInfo_[i].size = planeSize;

		if (bufferLength_ < offset + planeSize) {
			LOG(HAL, Error) << "Plane " << i << " is out of buffer:"
					<< " plane offset=" << offset
					<< ", plane size=" << planeSize
					<< ", buffer length=" << bufferLength_;
			return;
		}

		offset += planeSize;
	}
}

CameraBuffer::Private::~Private()
{
}

unsigned int CameraBuffer::Private::numPlanes() const
{
	return planeInfo_.size();
}

Span<uint8_t> CameraBuffer::Private::plane(unsigned int plane)
{
	if (!mapped_)
		map();
	if (!mapped_)
		return {};

	return planes_[plane];
}

unsigned int CameraBuffer::Private::stride(unsigned int plane) const
{
	if (plane >= planeInfo_.size())
		return 0;

	return planeInfo_[plane].stride;
}

unsigned int CameraBuffer::Private::offset(unsigned int plane) const
{
	if (plane >= planeInfo_.size())
		return 0;

	return planeInfo_[plane].offset;
}

unsigned int CameraBuffer::Private::size(unsigned int plane) const
{
	if (plane >= planeInfo_.size())
		return 0;

	return planeInfo_[plane].size;
}

size_t CameraBuffer::Private::jpegBufferSize(size_t maxJpegBufferSize) const
{
	ASSERT(bufferLength_ >= 0);

	return std::min<unsigned int>(bufferLength_, maxJpegBufferSize);
}

void CameraBuffer::Private::map()
{
	ASSERT(fd_ != -1);
	ASSERT(bufferLength_ >= 0);

	void *address = mmap(nullptr, bufferLength_, flags_, MAP_SHARED, fd_, 0);
	if (address == MAP_FAILED) {
		error_ = -errno;
		LOG(HAL, Error) << "Failed to mmap plane";
		return;
	}
	maps_.emplace_back(static_cast<uint8_t *>(address), bufferLength_);

	planes_.reserve(planeInfo_.size());
	for (const auto &info : planeInfo_) {
		planes_.emplace_back(
			static_cast<uint8_t *>(address) + info.offset, info.size);
	}

	mapped_ = true;
}

PUBLIC_CAMERA_BUFFER_IMPLEMENTATION
