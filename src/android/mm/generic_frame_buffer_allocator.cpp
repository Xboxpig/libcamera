/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Allocate FrameBuffer for Android HAL internal streams.
 *
 * TB8703N (SPEC-CAMERA-02 C4): the stock implementation allocates through
 * the legacy gralloc0 module via hw_get_module(), which aborts inside the
 * camera provider process on this platform.  Internal stream buffers are
 * only ever CPU-mapped (the softISP writes them, the JPEG/YUV post
 * processors read them with mmap), so allocate them directly from a
 * dma-buf heap instead and skip gralloc entirely.
 */

#include <memory>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/shared_fd.h>
#include <libcamera/base/unique_fd.h>
#include <libcamera/base/utils.h>

#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/formats.h"
#include "libcamera/internal/framebuffer.h"

#include <hardware/camera3.h>

#include "../camera_device.h"
#include "../frame_buffer_allocator.h"
#include "../hal_framebuffer.h"

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

namespace {
class GenericFrameBufferData : public FrameBuffer::Private
{
	LIBCAMERA_DECLARE_PUBLIC(FrameBuffer)

public:
	GenericFrameBufferData(Span<const FrameBuffer::Plane> planes)
		: FrameBuffer::Private(planes)
	{
	}
};
} /* namespace */

class PlatformFrameBufferAllocator::Private : public Extensible::Private
{
	LIBCAMERA_DECLARE_PUBLIC(PlatformFrameBufferAllocator)

public:
	Private(CameraDevice *const cameraDevice)
		: cameraDevice_(cameraDevice),
		  allocator_(DmaBufAllocator::DmaBufAllocatorFlag::SystemHeap |
			     DmaBufAllocator::DmaBufAllocatorFlag::CmaHeap |
			     DmaBufAllocator::DmaBufAllocatorFlag::UDmaBuf)
	{
		if (!allocator_.isValid())
			LOG(HAL, Error)
				<< "No dma-buf heap available for HAL internal buffers";
	}

	std::unique_ptr<HALFrameBuffer>
	allocate(int halPixelFormat, const libcamera::Size &size, uint32_t usage);

private:
	const CameraDevice *const cameraDevice_;
	DmaBufAllocator allocator_;
};

std::unique_ptr<HALFrameBuffer>
PlatformFrameBufferAllocator::Private::allocate(int halPixelFormat,
						const libcamera::Size &size,
						[[maybe_unused]] uint32_t usage)
{
	if (!allocator_.isValid()) {
		LOG(HAL, Error) << "No dma-buf heap available";
		return nullptr;
	}

	const libcamera::PixelFormat pixelFormat =
		cameraDevice_->capabilities()->toPixelFormat(halPixelFormat);
	const auto &info = PixelFormatInfo::info(pixelFormat);
	if (!info.isValid()) {
		LOG(HAL, Error) << "Invalid pixel format " << pixelFormat;
		return nullptr;
	}

	/*
	 * Match the layout the softISP produces and the post-processors
	 * expect: luma stride aligned to 8 bytes, all planes stored
	 * consecutively in a single dma-buf.
	 */
	const unsigned int stride = info.stride(size.width, 0, 8);

	size_t frameSize = 0;
	for (unsigned int i = 0; i < info.numPlanes(); i++)
		frameSize += info.planeSize(size.height, i, stride);

	UniqueFD allocFd = allocator_.alloc("libcamera-HAL-internal", frameSize);
	if (!allocFd.isValid()) {
		LOG(HAL, Error) << "dma-buf allocation of " << frameSize
				<< " bytes failed";
		return nullptr;
	}

	SharedFD fd{ std::move(allocFd) };
	std::vector<FrameBuffer::Plane> planes(info.numPlanes());
	size_t offset = 0;
	for (auto [i, plane] : utils::enumerate(planes)) {
		const size_t planeSize = info.planeSize(size.height, i, stride);

		plane.fd = fd;
		plane.offset = offset;
		plane.length = planeSize;
		offset += planeSize;
	}

	return std::make_unique<HALFrameBuffer>(
		std::make_unique<GenericFrameBufferData>(planes), nullptr);
}

PUBLIC_FRAME_BUFFER_ALLOCATOR_IMPLEMENTATION
