// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0

#ifndef VAAPI_RGB_CONVERTER_HPP_
#define VAAPI_RGB_CONVERTER_HPP_

#include <cstdint>

extern "C" {
#include <libavfilter/avfilter.h>
#include <libavutil/frame.h>
}

namespace ffmpeg_encoder_decoder
{
class VaapiRgbConverter
{
public:
  ~VaapiRgbConverter();
  // Configure packed RGB upload and return a reference to the NV12 surface pool
  AVBufferRef * initialize(AVBufferRef * device, int width, int height, AVRational time_base);
  void convert(AVFrame * packed, AVFrame * nv12);

private:
  AVFilterContext * addFilter(const char * name, const char * args, AVBufferRef * device = nullptr);
  AVFilterGraph * graph_{nullptr};
  AVFilterContext * source_{nullptr};
  AVFilterContext * sink_{nullptr};
};
}  // namespace ffmpeg_encoder_decoder
#endif  // VAAPI_RGB_CONVERTER_HPP_
