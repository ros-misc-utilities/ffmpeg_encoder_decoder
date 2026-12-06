// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0

#include "vaapi_rgb_converter.hpp"

#include <ffmpeg_encoder_decoder/utils.hpp>
#include <sstream>
#include <stdexcept>

extern "C" {
#include <libavfilter/buffersink.h>
#include <libavfilter/buffersrc.h>
}

namespace ffmpeg_encoder_decoder
{
VaapiRgbConverter::~VaapiRgbConverter() { avfilter_graph_free(&graph_); }

AVFilterContext * VaapiRgbConverter::addFilter(
  const char * name, const char * args, AVBufferRef * device)
{
  const AVFilter * filter = avfilter_get_by_name(name);
  if (!filter) {
    throw std::runtime_error(std::string("missing FFmpeg filter: ") + name);
  }
  auto * ctx = avfilter_graph_alloc_filter(graph_, filter, name);
  if (!ctx) {
    throw std::runtime_error(std::string("cannot allocate FFmpeg filter: ") + name);
  }
  if (device) {
    ctx->hw_device_ctx = av_buffer_ref(device);
    if (!ctx->hw_device_ctx) {
      throw std::runtime_error("cannot reference VAAPI device");
    }
  }
  utils::check_for_err(name, avfilter_init_str(ctx, args));
  return ctx;
}

AVBufferRef * VaapiRgbConverter::initialize(
  AVBufferRef * device, int width, int height, AVRational time_base)
{
  graph_ = avfilter_graph_alloc();
  if (!graph_) {
    throw std::runtime_error("cannot allocate VAAPI filter graph");
  }
  graph_->nb_threads = 1;
  std::ostringstream args;
  args << "video_size=" << width << "x" << height << ":pix_fmt=rgba:time_base=" << time_base.num
       << "/" << time_base.den << ":pixel_aspect=1/1";
  source_ = addFilter("buffer", args.str().c_str());
  auto * upload = addFilter("hwupload", nullptr, device);
  // Match swscale's default SD matrix and limited-range NV12
  auto * scale =
    addFilter("scale_vaapi", "format=nv12:out_color_matrix=smpte170m:out_range=limited");
  sink_ = addFilter("buffersink", nullptr);
  utils::check_for_err("link RGB upload", avfilter_link(source_, 0, upload, 0));
  utils::check_for_err("link VAAPI conversion", avfilter_link(upload, 0, scale, 0));
  utils::check_for_err("link NV12 output", avfilter_link(scale, 0, sink_, 0));
  utils::check_for_err("configure VAAPI conversion", avfilter_graph_config(graph_, nullptr));
  auto * pool = av_buffersink_get_hw_frames_ctx(sink_);
  auto * ref = pool ? av_buffer_ref(pool) : nullptr;
  if (!ref) {
    throw std::runtime_error("missing VAAPI NV12 output surface pool");
  }
  return ref;
}

void VaapiRgbConverter::convert(AVFrame * packed, AVFrame * nv12)
{
  av_frame_unref(nv12);
  utils::check_for_err(
    "queue packed RGB", av_buffersrc_add_frame_flags(source_, packed, AV_BUFFERSRC_FLAG_KEEP_REF));
  utils::check_for_err("receive VAAPI NV12 surface", av_buffersink_get_frame(sink_, nv12));
}
}  // namespace ffmpeg_encoder_decoder
