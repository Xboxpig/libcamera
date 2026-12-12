/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <string>

#include <hardware/camera3.h>
#include <libcamera/formats.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>
#include "libcamera/internal/mapped_framebuffer.h"
#include "camera_metadata.h"

class TbFocus
{
public:
	static bool supported(const std::string &id, int *far = nullptr, int *near = nullptr)
	{
		if (id != "/base/soc@0/cci@1b0c000/i2c-bus@0/camera-sensor@10")
			return false;
		FILE *f = fopen("/sys/bus/i2c/devices/0-000c/calibration", "re");
		if (!f)
			return false;
		int low, inf, macro, high;
		int n = fscanf(f, "%d %d %d %d", &low, &inf, &macro, &high);
		fclose(f);
		if (n != 4 || low < 0 || low > inf || macro <= inf || high < macro || high > 1023)
			return false;
		if (far && near) {
			*far = inf;
			*near = macro;
		}
		return true;
	}

	void stop()
	{
		if (powered_)
			command("active", 0);
		*this = TbFocus{};
	}

	uint8_t mode = ANDROID_CONTROL_AF_MODE_OFF;
	uint8_t state = ANDROID_CONTROL_AF_STATE_INACTIVE;
	uint8_t trigger = ANDROID_CONTROL_AF_TRIGGER_IDLE;

	void process(const std::string &id, libcamera::Request *request, const CameraMetadata &settings)
	{
		if (!checked_) {
			checked_ = true;
			enabled_ = supported(id, &far_, &near_);
		}
		if (!enabled_)
			return;

		camera_metadata_ro_entry_t entry;
		uint8_t previous = mode;
		mode = settings.getEntry(ANDROID_CONTROL_AF_MODE, &entry)
			? entry.data.u8[0] : static_cast<uint8_t>(ANDROID_CONTROL_AF_MODE_OFF);
		trigger = settings.getEntry(ANDROID_CONTROL_AF_TRIGGER, &entry)
			? entry.data.u8[0] : static_cast<uint8_t>(ANDROID_CONTROL_AF_TRIGGER_IDLE);
		if (!powered_) {
			if (!command("active", 1)) {
				enabled_ = false;
				return;
			}
			powered_ = true;
		}
		bool continuous = mode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE ||
				  mode == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
		if (previous != mode || trigger == ANDROID_CONTROL_AF_TRIGGER_CANCEL) {
			state = ANDROID_CONTROL_AF_STATE_INACTIVE;
			locked_ = scanning_ = false;
			bad_ = 0;
		}
		if (mode == ANDROID_CONTROL_AF_MODE_OFF) {
			state = move(far_) ? ANDROID_CONTROL_AF_STATE_INACTIVE
					     : ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
			return;
		}
		if (trigger == ANDROID_CONTROL_AF_TRIGGER_START && !locked_) {
			locked_ = true;
			if (state == ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED)
				state = ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
			else
				begin();
		} else if (continuous && state == ANDROID_CONTROL_AF_STATE_INACTIVE) {
			begin();
		}
		if (pos_ < 0)
			move(far_);
		if (settle_ > 0) {
			--settle_;
			return;
		}
		if (!scanning_ && (!continuous || locked_))
			return;
		double metric = sharpness(request);
		if (metric < 0)
			return;
		if (!scanning_) {
			if (metric < best_ * 0.52 || (state == ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED &&
			    metric > best_ * 1.8 + 1)) {
				if (++bad_ >= 10)
					begin();
			} else {
				bad_ = 0;
			}
			return;
		}

		if (metric > best_) {
			best_ = metric;
			bestPos_ = pos_;
		}
		worst_ = std::min(worst_, metric);
		if (++sample_ < 7) {
			move(far_ + (near_ - far_) * sample_ / 6);
		} else if (sample_ == 7) {
			coarse_ = bestPos_;
			move(std::max(far_, coarse_ - (near_ - far_) / 12));
		} else if (sample_ == 8) {
			move(std::min(near_, coarse_ + (near_ - far_) / 12));
		} else {
			bool ok = move(bestPos_) && best_ > 1.0 && best_ > worst_ * 1.08;
			scanning_ = false;
			if (locked_)
				state = ok ? ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED
					   : ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
			else
				state = ok ? ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED
					   : ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
		}
	}

private:
	static bool command(const char *name, int value)
	{
		std::string path = std::string("/sys/bus/i2c/devices/0-000c/") + name;
		int fd = open(path.c_str(), O_WRONLY | O_CLOEXEC);
		if (fd < 0)
			return false;
		std::string s = std::to_string(value);
		bool ok = ::write(fd, s.data(), s.size()) == static_cast<ssize_t>(s.size());
		close(fd);
		return ok;
	}

	bool move(int pos)
	{
		if (pos_ == pos)
			return true;
		if (!command("focus", pos)) {
			scanning_ = false;
			state = locked_ ? ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED
					: ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
			pos_ = -1;
			return false;
		}
		pos_ = pos;
		settle_ = 3;
		return true;
	}

	void begin()
	{
		state = locked_ ? ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN
				: ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
		sample_ = bad_ = 0;
		bestPos_ = far_;
		best_ = 0;
		worst_ = 1e9;
		scanning_ = true;
		move(far_);
		settle_ = 10;
	}

	static double sharpness(libcamera::Request *request)
	{
		using namespace libcamera;
		for (const auto &[stream, buffer] : request->buffers()) {
			const auto &c = stream->configuration();
			if (c.pixelFormat != formats::NV12 && c.pixelFormat != formats::NV21)
				continue;
			MappedFrameBuffer map(buffer, MappedFrameBuffer::MapFlag::Read);
			if (!map.isValid() || map.planes().empty())
				continue;
			unsigned int w = c.size.width, h = c.size.height, s = c.stride;
			if (w < 32 || h < 32 || s < w || map.planes()[0].size() < size_t(s) * h)
				continue;
			const uint8_t *p = map.planes()[0].data();
			double score = 0, light = 0;
			unsigned int count = 0;
			for (unsigned int y = h / 4; y < 3 * h / 4; y += 4) {
				for (unsigned int x = w / 4; x < 3 * w / 4; x += 4) {
					const uint8_t *q = p + y * s + x;
					int dx = q[2] + q[2 + s] - q[0] - q[s];
					int dy = q[2 * s] + q[2 * s + 1] - q[0] - q[1];
					score += dx * dx + dy * dy;
					light += q[0] + 16;
					++count;
				}
			}
			/* Ignore noise when the centre is nearly black or clipped. */
			if (light < 42 * count || light > 245 * count)
				return 0;
			return score / light;
		}
		return -1;
	}

	bool checked_ = false, enabled_ = false, powered_ = false;
	bool scanning_ = false, locked_ = false;
	int far_ = 0, near_ = 0, pos_ = -1;
	int sample_ = 0, settle_ = 0, bad_ = 0, bestPos_ = 0, coarse_ = 0;
	double best_ = 0, worst_ = 0;
};
