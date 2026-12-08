// Copyright 2026 usb_cam Authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// @file v4l2_virtual_camera.cpp
/// @brief LD_PRELOAD V4L2 "virtual camera" for testing usb_cam without hardware.
///
/// The host has no /dev/video* (and no v4l2loopback module), so the real node
/// cannot open a device.  This preload library emulates the V4L2 ioctl/mmap
/// protocol on a character device that already exists: by default /dev/null,
/// which passes usb_cam's `stat()` S_ISCHR check and `open(O_RDWR)`.
///
/// Frames are real JPEG images extracted from a recording
/// (`extract_frames.py`, topic /rgb_camera_back/compressed) and are replayed as
/// an MJPEG V4L2 stream.  Everything above V4L2 therefore runs unmodified:
/// ffmpeg MJPEG decode, frame sanity drops, CPU/GPU undistort, image +
/// camera_info publishing and the watchdog.
///
/// Environment:
///   USB_CAM_VIRTUAL_DEVICE            device path to hijack (default /dev/null)
///   USB_CAM_VIRTUAL_FRAMES            directory with *.jpg frames
///   USB_CAM_VIRTUAL_FPS               reported frame rate (default 10)
///   USB_CAM_VIRTUAL_BAD_FRAME_EVERY   every Nth frame is a payload without a
///                                     JPEG SOI marker (default 0 = never)
///   USB_CAM_VIRTUAL_MAX_FRAMES        cap on loaded frames (default 300)
///
/// Build: CMake target `usb_cam_virtual_camera` (test/virtual_camera).
/// Run:   `run_virtual_camera.sh` sets the preload and parameters.

#include <dlfcn.h>
#include <fcntl.h>
#include <linux/version.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

// jpeglib.h uses FILE in its prototypes: the C I/O header must come first.
#include <cstdio>

#include <jpeglib.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <csetjmp>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

namespace
{

// ---------------------------------------------------------------------------
// libc function resolution (the real implementations, used for pass-through)
// ---------------------------------------------------------------------------

template<typename Function>
Function resolve_next(const char * name)
{
  void * symbol = dlsym(RTLD_NEXT, name);
  Function function = nullptr;
  static_assert(sizeof(function) == sizeof(symbol), "function pointer size mismatch");
  std::memcpy(&function, &symbol, sizeof(function));
  return function;
}

using open_fn = int (*)(const char *, int, ...);
using close_fn = int (*)(int);
using ioctl_fn = int (*)(int, unsigned long, ...);
using mmap_fn = void * (*)(void *, size_t, int, int, int, off_t);

open_fn real_open()
{
  static open_fn function = resolve_next<open_fn>("open");
  return function;
}

open_fn real_open64()
{
  static open_fn function = resolve_next<open_fn>("open64");
  return function != nullptr ? function : real_open();
}

int call_real_open(const char * path, int flags, int mode)
{
  // open64 is an alias of open on modern glibc; either symbol is fine.
  return real_open64()(path, flags, mode);
}

close_fn real_close()
{
  static close_fn function = resolve_next<close_fn>("close");
  return function;
}

ioctl_fn real_ioctl()
{
  static ioctl_fn function = resolve_next<ioctl_fn>("ioctl");
  return function;
}

mmap_fn real_mmap()
{
  static mmap_fn function = resolve_next<mmap_fn>("mmap");
  return function;
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

void log_line(const char * format, ...)
{
  va_list arguments;
  va_start(arguments, format);
  std::fputs("[virtual_cam] ", stderr);
  std::vfprintf(stderr, format, arguments);
  std::fputc('\n', stderr);
  va_end(arguments);
}

std::string env_string(const char * name, const char * fallback)
{
  const char * value = std::getenv(name);
  return (value != nullptr && value[0] != '\0') ? std::string(value) : std::string(fallback);
}

long env_long(const char * name, long fallback)
{
  const char * value = std::getenv(name);
  if (value == nullptr || value[0] == '\0') {
    return fallback;
  }
  char * end = nullptr;
  const long parsed = std::strtol(value, &end, 10);
  return (end != value) ? parsed : fallback;
}

// ---------------------------------------------------------------------------
// JPEG codec (libjpeg) with setjmp-based error recovery
// ---------------------------------------------------------------------------

struct JpegError {
  struct jpeg_error_mgr pub;
  std::jmp_buf jump;
  char message[JMSG_LENGTH_MAX];
};

void jpeg_error_exit(j_common_ptr info)
{
  auto * error = reinterpret_cast<JpegError *>(info->err);
  (*info->err->format_message)(info, error->message);
  std::longjmp(error->jump, 1);
}

bool jpeg_dimensions(const std::vector<uint8_t> & jpeg, int * width, int * height)
{
  jpeg_decompress_struct info{};
  JpegError error{};
  info.err = jpeg_std_error(&error.pub);
  error.pub.error_exit = jpeg_error_exit;
  if (setjmp(error.jump) != 0) {
    jpeg_destroy_decompress(&info);
    return false;
  }
  jpeg_create_decompress(&info);
  jpeg_mem_src(&info, jpeg.data(), static_cast<unsigned long>(jpeg.size()));
  if (jpeg_read_header(&info, TRUE) != JPEG_HEADER_OK) {
    jpeg_destroy_decompress(&info);
    return false;
  }
  *width = static_cast<int>(info.image_width);
  *height = static_cast<int>(info.image_height);
  jpeg_destroy_decompress(&info);
  return true;
}

bool decode_jpeg(const std::vector<uint8_t> & jpeg, int * width, int * height,
  std::vector<uint8_t> * rgb)
{
  jpeg_decompress_struct info{};
  JpegError error{};
  info.err = jpeg_std_error(&error.pub);
  error.pub.error_exit = jpeg_error_exit;
  if (setjmp(error.jump) != 0) {
    jpeg_destroy_decompress(&info);
    log_line("cannot decode JPEG: %s", error.message);
    return false;
  }
  jpeg_create_decompress(&info);
  jpeg_mem_src(&info, jpeg.data(), static_cast<unsigned long>(jpeg.size()));
  jpeg_read_header(&info, TRUE);
  info.out_color_space = JCS_RGB;
  jpeg_start_decompress(&info);

  const int image_width = static_cast<int>(info.output_width);
  const int image_height = static_cast<int>(info.output_height);
  rgb->assign(static_cast<size_t>(image_width) * image_height * 3u, 0);
  const size_t stride = static_cast<size_t>(image_width) * 3u;
  while (info.output_scanline < info.output_height) {
    JSAMPROW row = rgb->data() + stride * info.output_scanline;
    jpeg_read_scanlines(&info, &row, 1);
  }
  *width = image_width;
  *height = image_height;
  jpeg_finish_decompress(&info);
  jpeg_destroy_decompress(&info);
  return true;
}

bool encode_jpeg(const std::vector<uint8_t> & rgb, int width, int height, int quality,
  std::vector<uint8_t> * jpeg)
{
  jpeg_compress_struct info{};
  JpegError error{};
  info.err = jpeg_std_error(&error.pub);
  error.pub.error_exit = jpeg_error_exit;
  if (setjmp(error.jump) != 0) {
    jpeg_destroy_compress(&info);
    log_line("cannot encode JPEG: %s", error.message);
    return false;
  }
  jpeg_create_compress(&info);
  unsigned char * buffer = nullptr;
  unsigned long size = 0;
  jpeg_mem_dest(&info, &buffer, &size);
  info.image_width = width;
  info.image_height = height;
  info.input_components = 3;
  info.in_color_space = JCS_RGB;
  jpeg_set_defaults(&info);
  // The UVC MJPEG stream is 4:2:2, and MJPEG2RGB builds its sws context from
  // the av_device_format parameter (YUV422P for the back camera).  Always
  // encode 4:2:2: feeding a 4:2:0 JPEG into that context makes sws_scale walk
  // chroma planes with the wrong geometry and crash.
  jpeg_set_colorspace(&info, JCS_YCbCr);
  info.comp_info[0].h_samp_factor = 2;
  info.comp_info[0].v_samp_factor = 1;
  info.comp_info[1].h_samp_factor = 1;
  info.comp_info[1].v_samp_factor = 1;
  info.comp_info[2].h_samp_factor = 1;
  info.comp_info[2].v_samp_factor = 1;
  jpeg_set_quality(&info, quality, TRUE);
  jpeg_start_compress(&info, TRUE);
  const size_t stride = static_cast<size_t>(width) * 3u;
  while (info.next_scanline < info.image_height) {
    JSAMPROW row = const_cast<unsigned char *>(rgb.data()) + stride * info.next_scanline;
    jpeg_write_scanlines(&info, &row, 1);
  }
  jpeg_finish_compress(&info);
  jpeg->assign(buffer, buffer + size);
  std::free(buffer);
  jpeg_destroy_compress(&info);
  return true;
}

void resize_rgb(const std::vector<uint8_t> & source, int source_width, int source_height,
  int width, int height, std::vector<uint8_t> * destination)
{
  destination->assign(static_cast<size_t>(width) * height * 3u, 0);
  const double scale_x = static_cast<double>(source_width) / width;
  const double scale_y = static_cast<double>(source_height) / height;
  for (int y = 0; y < height; ++y) {
    const double source_y = (y + 0.5) * scale_y - 0.5;
    const int y0 = std::clamp(static_cast<int>(source_y), 0, source_height - 1);
    const int y1 = std::min(y0 + 1, source_height - 1);
    const double fy = std::clamp(source_y - y0, 0.0, 1.0);
    for (int x = 0; x < width; ++x) {
      const double source_x = (x + 0.5) * scale_x - 0.5;
      const int x0 = std::clamp(static_cast<int>(source_x), 0, source_width - 1);
      const int x1 = std::min(x0 + 1, source_width - 1);
      const double fx = std::clamp(source_x - x0, 0.0, 1.0);
      for (int channel = 0; channel < 3; ++channel) {
        const auto at = [&](int px, int py) {
            return static_cast<double>(
              source[(static_cast<size_t>(py) * source_width + px) * 3u +
                static_cast<size_t>(channel)]);
          };
        const double top = at(x0, y0) * (1.0 - fx) + at(x1, y0) * fx;
        const double bottom = at(x0, y1) * (1.0 - fx) + at(x1, y1) * fx;
        const double value = top * (1.0 - fy) + bottom * fy;
        (*destination)[(static_cast<size_t>(y) * width + x) * 3u +
          static_cast<size_t>(channel)] = static_cast<uint8_t>(std::clamp(value, 0.0, 255.0));
      }
    }
  }
}

bool parse_solid_colour(const std::string & value, uint8_t * rgb)
{
  std::string lowered = value;
  std::transform(lowered.begin(), lowered.end(), lowered.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});
  if (lowered == "r" || lowered == "red") {
    rgb[0] = 255; rgb[1] = 0; rgb[2] = 0;
    return true;
  }
  if (lowered == "g" || lowered == "green") {
    rgb[0] = 0; rgb[1] = 255; rgb[2] = 0;
    return true;
  }
  if (lowered == "b" || lowered == "blue") {
    rgb[0] = 0; rgb[1] = 0; rgb[2] = 255;
    return true;
  }
  int red = 0;
  int green = 0;
  int blue = 0;
  if (std::sscanf(lowered.c_str(), "%d,%d,%d", &red, &green, &blue) == 3) {
    rgb[0] = static_cast<uint8_t>(std::clamp(red, 0, 255));
    rgb[1] = static_cast<uint8_t>(std::clamp(green, 0, 255));
    rgb[2] = static_cast<uint8_t>(std::clamp(blue, 0, 255));
    return true;
  }
  return false;
}

void render_solid(int width, int height, const uint8_t * rgb,
  std::vector<uint8_t> * image)
{
  image->assign(static_cast<size_t>(width) * height * 3u, 0);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      uint8_t * pixel = image->data() + (static_cast<size_t>(y) * width + x) * 3u;
      pixel[0] = rgb[0];
      pixel[1] = rgb[1];
      pixel[2] = rgb[2];
    }
  }
}

// Fallback pattern used when no frame directory is configured: eight colour
// bars with a vertical brightness ramp.
void render_test_pattern(int width, int height, std::vector<uint8_t> * rgb)
{
  static const uint8_t bars[8][3] = {
    {255, 255, 255}, {255, 255, 0}, {0, 255, 255}, {0, 255, 0},
    {255, 0, 255}, {255, 0, 0}, {0, 0, 255}, {0, 0, 0},
  };
  rgb->assign(static_cast<size_t>(width) * height * 3u, 0);
  for (int y = 0; y < height; ++y) {
    const double ramp = 0.35 + 0.65 * (static_cast<double>(y) / height);
    for (int x = 0; x < width; ++x) {
      const int index = std::min(7, x * 8 / width);
      for (int channel = 0; channel < 3; ++channel) {
        (*rgb)[(static_cast<size_t>(y) * width + x) * 3u +
          static_cast<size_t>(channel)] =
          static_cast<uint8_t>(bars[index][channel] * ramp);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// Virtual camera state and V4L2 emulation
// ---------------------------------------------------------------------------

class VirtualCamera
{
public:
  static VirtualCamera & instance()
  {
    static VirtualCamera camera;
    return camera;
  }

  void note_open(const char * path, int fd)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_loaded();
    if (path == nullptr || device_path_ != path) {
      return;
    }
    fd_ = fd;
    log_line("hijacking %s (fd %d)", device_path_.c_str(), fd);
  }

  void note_close(int fd)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd != fd_) {
      return;
    }
    free_buffers();
    fd_ = -1;
  }

  bool handles(int fd) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return fd >= 0 && fd == fd_;
  }

  void * map_buffer(size_t length, off_t offset)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (offset < 0 || static_cast<size_t>(offset) + length > buffer_size_) {
      errno = EINVAL;
      return MAP_FAILED;
    }
    return buffer_ + static_cast<size_t>(offset);
  }

  int control(unsigned long request, void * argument)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_loaded();
    // usb_cam passes the request through an int (xioctl takes uint64_t, the
    // caller sign-extends).  The kernel only looks at the low 32 bits, so
    // normalize here as well; otherwise every _IOWR command would mismatch.
    switch (static_cast<unsigned int>(request)) {
      case VIDIOC_QUERYCAP:
        return querycap(argument);
      case VIDIOC_ENUM_FMT:
        return enum_format(argument);
      case VIDIOC_ENUM_FRAMESIZES:
        return enum_frame_size(argument);
      case VIDIOC_ENUM_FRAMEINTERVALS:
        return enum_frame_interval(argument);
      case VIDIOC_G_FMT:
        return get_format(argument);
      case VIDIOC_S_FMT:
        return set_format(argument);
      case VIDIOC_CROPCAP:
        return cropcap(argument);
      case VIDIOC_G_CROP:
      case VIDIOC_S_CROP:
        return 0;
      case VIDIOC_G_PARM:
        return get_streamparm(argument);
      case VIDIOC_S_PARM:
        return set_streamparm(argument);
      case VIDIOC_REQBUFS:
        return request_buffers(argument);
      case VIDIOC_QUERYBUF:
        return query_buffer(argument);
      case VIDIOC_QBUF:
        return queue_buffer(argument);
      case VIDIOC_DQBUF:
        return dequeue_buffer(argument);
      case VIDIOC_STREAMON:
        streaming_ = true;
        return 0;
      case VIDIOC_STREAMOFF:
        streaming_ = false;
        return 0;
      case VIDIOC_QUERYCTRL:
        return query_control(argument);
      case VIDIOC_G_CTRL:
      case VIDIOC_S_CTRL:
        return 0;
      case VIDIOC_G_INPUT:
        if (argument != nullptr) {
          *static_cast<int *>(argument) = 0;
        }
        return 0;
      case VIDIOC_S_INPUT:
        return 0;
      default:
        errno = ENOTTY;
        return -1;
    }
  }

private:
  VirtualCamera() = default;

  struct SourceFrame
  {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> jpeg;
  };

  // -- device / frame setup ------------------------------------------------

  void ensure_loaded()
  {
    if (loaded_) {
      return;
    }
    loaded_ = true;
    device_path_ = env_string("USB_CAM_VIRTUAL_DEVICE", "/dev/null");
    fps_ = static_cast<uint32_t>(std::clamp(env_long("USB_CAM_VIRTUAL_FPS", 10), 1L, 240L));
    bad_frame_every_ = static_cast<int>(std::max(env_long("USB_CAM_VIRTUAL_BAD_FRAME_EVERY", 0), 0L));
    const long max_frames = std::max(env_long("USB_CAM_VIRTUAL_MAX_FRAMES", 300), 1L);
    const std::string frames_dir = env_string("USB_CAM_VIRTUAL_FRAMES", "");

    const std::string solid = env_string("USB_CAM_VIRTUAL_SOLID", "");
    if (!solid.empty()) {
      solid_mode_ = parse_solid_colour(solid, solid_rgb_);
      if (!solid_mode_) {
        log_line("cannot parse USB_CAM_VIRTUAL_SOLID='%s'; using the frame directory",
          solid.c_str());
      }
    }
    if (solid_mode_) {
      log_line("solid colour mode: R=%u G=%u B=%u (frames directory ignored)",
        solid_rgb_[0], solid_rgb_[1], solid_rgb_[2]);
    } else {
      load_frames(frames_dir, static_cast<size_t>(max_frames));
    }
    if (!frames_source_.empty()) {
      width_ = frames_source_.front().width;
      height_ = frames_source_.front().height;
    } else {
      if (!solid_mode_) {
        log_line("no frames in '%s'; falling back to the built-in test pattern",
          frames_dir.empty() ? "<unset>" : frames_dir.c_str());
      }
      // Solid mode: S_FMT supplies the geometry before any frame is built.
      width_ = 640;
      height_ = 480;
    }
    update_sizeimage();
    log_line("device=%s fps=%u bad_every=%d frames=%zu (%dx%d) sizeimage=%u",
      device_path_.c_str(), fps_, bad_frame_every_, frames_source_.size(),
      width_, height_, sizeimage_);
  }

  void load_frames(const std::string & directory, size_t max_frames)
  {
    if (directory.empty() || !std::filesystem::is_directory(directory)) {
      return;
    }
    std::vector<std::string> paths;
    std::error_code error;
    for (const auto & entry : std::filesystem::directory_iterator(directory, error)) {
      if (!entry.is_regular_file(error)) {
        continue;
      }
      std::string extension = entry.path().extension().string();
      std::transform(extension.begin(), extension.end(), extension.begin(),
        [](unsigned char character) {return static_cast<char>(std::tolower(character));});
      if (extension == ".jpg" || extension == ".jpeg") {
        paths.push_back(entry.path().string());
      }
    }
    std::sort(paths.begin(), paths.end());
    if (paths.empty()) {
      return;
    }
    if (paths.size() > max_frames) {
      std::vector<std::string> sampled;
      sampled.reserve(max_frames);
      const double step = static_cast<double>(paths.size() - 1) / (max_frames - 1);
      for (size_t index = 0; index < max_frames; ++index) {
        sampled.push_back(paths[static_cast<size_t>(index * step + 0.5)]);
      }
      paths.swap(sampled);
    }
    for (const auto & path : paths) {
      std::ifstream stream(path, std::ios::binary);
      if (!stream) {
        continue;
      }
      std::vector<uint8_t> jpeg((std::istreambuf_iterator<char>(stream)),
        std::istreambuf_iterator<char>());
      SourceFrame frame;
      if (jpeg.size() < 2 || jpeg[0] != 0xFF || jpeg[1] != 0xD8 ||
        !jpeg_dimensions(jpeg, &frame.width, &frame.height))
      {
        log_line("skipping non-JPEG file %s", path.c_str());
        continue;
      }
      // Normalize every source frame to 4:2:2 (see encode_jpeg): the bag's
      // compressed topic is 4:2:0 because it was re-encoded by OpenCV.
      int normalized_width = 0;
      int normalized_height = 0;
      std::vector<uint8_t> rgb;
      if (decode_jpeg(jpeg, &normalized_width, &normalized_height, &rgb) &&
        encode_jpeg(rgb, normalized_width, normalized_height, 92, &frame.jpeg))
      {
        frame.width = normalized_width;
        frame.height = normalized_height;
      } else {
        frame.jpeg = std::move(jpeg);
      }
      frames_source_.push_back(std::move(frame));
    }
  }

  bool ensure_format(int width, int height)
  {
    if (!frames_.empty() && width_ == width && height_ == height) {
      return true;
    }
    width_ = width;
    height_ = height;
    frames_.clear();

    if (solid_mode_) {
      std::vector<uint8_t> rgb;
      render_solid(width, height, solid_rgb_, &rgb);
      std::vector<uint8_t> jpeg;
      if (!encode_jpeg(rgb, width, height, 92, &jpeg)) {
        return false;
      }
      frames_.push_back(std::move(jpeg));
    } else if (frames_source_.empty()) {
      std::vector<uint8_t> rgb;
      render_test_pattern(width, height, &rgb);
      std::vector<uint8_t> jpeg;
      if (!encode_jpeg(rgb, width, height, 85, &jpeg)) {
        return false;
      }
      frames_.push_back(std::move(jpeg));
    } else {
      for (const auto & source : frames_source_) {
        if (source.width == width && source.height == height) {
          frames_.push_back(source.jpeg);
          continue;
        }
        int decoded_width = 0;
        int decoded_height = 0;
        std::vector<uint8_t> rgb;
        if (!decode_jpeg(source.jpeg, &decoded_width, &decoded_height, &rgb)) {
          continue;
        }
        std::vector<uint8_t> resized;
        resize_rgb(rgb, decoded_width, decoded_height, width, height, &resized);
        std::vector<uint8_t> jpeg;
        if (encode_jpeg(resized, width, height, 85, &jpeg)) {
          frames_.push_back(std::move(jpeg));
        }
      }
      if (frames_.empty()) {
        return false;
      }
    }
    free_buffers();
    update_sizeimage();
    log_line("stream geometry %dx%d: %zu frames ready (sizeimage %u)",
      width_, height_, frames_.size(), sizeimage_);
    return true;
  }

  void update_sizeimage()
  {
    size_t largest = 0;
    for (const auto & frame : frames_) {
      largest = std::max(largest, frame.size());
    }
    for (const auto & frame : frames_source_) {
      largest = std::max(largest, frame.jpeg.size());
    }
    const size_t geometric = static_cast<size_t>(width_) * static_cast<size_t>(height_) * 2u;
    size_t sizeimage = std::max<size_t>({largest, geometric, 1024u});
    if (sizeimage > 64u * 1024u * 1024u) {
      sizeimage = 64u * 1024u * 1024u;
    }
    sizeimage_ = static_cast<uint32_t>(sizeimage);
    bad_payload_.assign(std::min<size_t>(sizeimage_, 2048u), 0u);
  }

  // -- buffer management ---------------------------------------------------

  void allocate_buffers(size_t count)
  {
    free_buffers();
    buffer_size_ = count * static_cast<size_t>(sizeimage_);
    // aligned_alloc() requires the size to be a multiple of the alignment.
    const size_t aligned_size = (buffer_size_ + 4095u) / 4096u * 4096u;
    buffer_ = static_cast<uint8_t *>(std::aligned_alloc(4096, aligned_size));
    if (buffer_ == nullptr) {
      buffer_size_ = 0;
      return;
    }
    std::memset(buffer_, 0, buffer_size_);
    buffer_count_ = static_cast<uint32_t>(count);
    queued_.assign(count, false);
  }

  void free_buffers()
  {
    if (buffer_ != nullptr) {
      std::free(buffer_);
      buffer_ = nullptr;
    }
    buffer_size_ = 0;
    buffer_count_ = 0;
    queued_.clear();
  }

  // -- ioctl handlers ------------------------------------------------------

  int querycap(void * argument)
  {
    auto * capability = static_cast<struct v4l2_capability *>(argument);
    if (capability == nullptr) {
      errno = EINVAL;
      return -1;
    }
    std::memset(capability, 0, sizeof(*capability));
    std::snprintf(reinterpret_cast<char *>(capability->driver), sizeof(capability->driver),
      "usb_cam_virtual");
    std::snprintf(reinterpret_cast<char *>(capability->card), sizeof(capability->card),
      "usb_cam virtual camera");
    std::snprintf(reinterpret_cast<char *>(capability->bus_info), sizeof(capability->bus_info),
      "platform:virtual");
    capability->version = KERNEL_VERSION(6, 0, 0);
    capability->capabilities = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
      V4L2_CAP_TIMEPERFRAME;
    capability->device_caps = capability->capabilities;
    return 0;
  }

  int enum_format(void * argument)
  {
    auto * description = static_cast<struct v4l2_fmtdesc *>(argument);
    if (description == nullptr) {
      errno = EINVAL;
      return -1;
    }
    const uint32_t index = description->index;
    if (index != 0) {
      errno = EINVAL;
      return -1;
    }
    std::memset(description, 0, sizeof(*description));
    description->index = 0;
    description->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    description->pixelformat = V4L2_PIX_FMT_MJPEG;
    std::snprintf(reinterpret_cast<char *>(description->description),
      sizeof(description->description), "Motion-JPEG");
    return 0;
  }

  int enum_frame_size(void * argument)
  {
    auto * size = static_cast<struct v4l2_frmsizeenum *>(argument);
    if (size == nullptr) {
      errno = EINVAL;
      return -1;
    }
    const uint32_t index = size->index;
    if (index != 0) {
      errno = EINVAL;
      return -1;
    }
    std::memset(size, 0, sizeof(*size));
    size->index = 0;
    size->pixel_format = V4L2_PIX_FMT_MJPEG;
    size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
    size->discrete.width = static_cast<uint32_t>(width_);
    size->discrete.height = static_cast<uint32_t>(height_);
    return 0;
  }

  int enum_frame_interval(void * argument)
  {
    auto * interval = static_cast<struct v4l2_frmivalenum *>(argument);
    if (interval == nullptr) {
      errno = EINVAL;
      return -1;
    }
    const uint32_t index = interval->index;
    if (index != 0) {
      errno = EINVAL;
      return -1;
    }
    std::memset(interval, 0, sizeof(*interval));
    interval->index = 0;
    interval->pixel_format = V4L2_PIX_FMT_MJPEG;
    interval->width = static_cast<uint32_t>(width_);
    interval->height = static_cast<uint32_t>(height_);
    interval->type = V4L2_FRMIVAL_TYPE_DISCRETE;
    interval->discrete.numerator = 1;
    interval->discrete.denominator = fps_;
    return 0;
  }

  void fill_pix(struct v4l2_pix_format * pix) const
  {
    pix->width = static_cast<uint32_t>(width_);
    pix->height = static_cast<uint32_t>(height_);
    pix->pixelformat = V4L2_PIX_FMT_MJPEG;
    pix->field = V4L2_FIELD_NONE;
    pix->bytesperline = 0;
    pix->sizeimage = sizeimage_;
    pix->colorspace = V4L2_COLORSPACE_SRGB;
    pix->priv = 0;
    pix->flags = 0;
    pix->ycbcr_enc = 0;
    pix->quantization = 0;
    pix->xfer_func = 0;
  }

  int get_format(void * argument)
  {
    auto * format = static_cast<struct v4l2_format *>(argument);
    if (format == nullptr || format->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
      errno = EINVAL;
      return -1;
    }
    fill_pix(&format->fmt.pix);
    return 0;
  }

  int set_format(void * argument)
  {
    auto * format = static_cast<struct v4l2_format *>(argument);
    if (format == nullptr || format->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
      errno = EINVAL;
      return -1;
    }
    const int width = static_cast<int>(format->fmt.pix.width);
    const int height = static_cast<int>(format->fmt.pix.height);
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384) {
      errno = EINVAL;
      return -1;
    }
    if (format->fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
      errno = EINVAL;
      return -1;
    }
    if (!ensure_format(width, height)) {
      errno = ENOMEM;
      return -1;
    }
    fill_pix(&format->fmt.pix);
    return 0;
  }

  int cropcap(void * argument)
  {
    auto * capability = static_cast<struct v4l2_cropcap *>(argument);
    if (capability == nullptr) {
      errno = EINVAL;
      return -1;
    }
    capability->bounds.left = 0;
    capability->bounds.top = 0;
    capability->bounds.width = static_cast<uint32_t>(width_);
    capability->bounds.height = static_cast<uint32_t>(height_);
    capability->defrect = capability->bounds;
    capability->pixelaspect.numerator = 1;
    capability->pixelaspect.denominator = 1;
    return 0;
  }

  int get_streamparm(void * argument)
  {
    auto * parameters = static_cast<struct v4l2_streamparm *>(argument);
    if (parameters == nullptr || parameters->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
      errno = EINVAL;
      return -1;
    }
    parameters->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
    parameters->parm.capture.timeperframe.numerator = 1;
    parameters->parm.capture.timeperframe.denominator = fps_;
    parameters->parm.capture.readbuffers = buffer_count_;
    return 0;
  }

  int set_streamparm(void * argument)
  {
    auto * parameters = static_cast<struct v4l2_streamparm *>(argument);
    if (parameters == nullptr || parameters->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) {
      errno = EINVAL;
      return -1;
    }
    const uint32_t numerator = parameters->parm.capture.timeperframe.numerator;
    const uint32_t denominator = parameters->parm.capture.timeperframe.denominator;
    if (numerator > 0 && denominator > 0) {
      const uint32_t fps = std::clamp(denominator / numerator, 1u, 240u);
      fps_ = fps;
    }
    return get_streamparm(argument);
  }

  int request_buffers(void * argument)
  {
    auto * request = static_cast<struct v4l2_requestbuffers *>(argument);
    if (request == nullptr || request->memory != V4L2_MEMORY_MMAP ||
      request->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
    {
      errno = EINVAL;
      return -1;
    }
    if (frames_.empty() && !ensure_format(width_, height_)) {
      errno = ENOMEM;
      return -1;
    }
    if (request->count == 0) {
      free_buffers();
      request->count = 0;
      return 0;
    }
    const size_t count = std::clamp<size_t>(request->count, 1u, 8u);
    allocate_buffers(count);
    if (buffer_ == nullptr) {
      errno = ENOMEM;
      return -1;
    }
    request->count = buffer_count_;
    log_line("requested %zu mmap buffers of %u bytes", count, sizeimage_);
    return 0;
  }

  int query_buffer(void * argument)
  {
    auto * buffer = static_cast<struct v4l2_buffer *>(argument);
    if (buffer == nullptr || buffer->memory != V4L2_MEMORY_MMAP) {
      errno = EINVAL;
      return -1;
    }
    if (buffer->index >= buffer_count_) {
      errno = EINVAL;
      return -1;
    }
    buffer->length = sizeimage_;
    buffer->m.offset = buffer->index * sizeimage_;
    buffer->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer->field = V4L2_FIELD_NONE;
    buffer->flags = 0;
    buffer->bytesused = 0;
    return 0;
  }

  int queue_buffer(void * argument)
  {
    auto * buffer = static_cast<struct v4l2_buffer *>(argument);
    if (buffer == nullptr || buffer->memory != V4L2_MEMORY_MMAP ||
      buffer->index >= buffer_count_)
    {
      errno = EINVAL;
      return -1;
    }
    queued_[buffer->index] = true;
    return 0;
  }

  int dequeue_buffer(void * argument)
  {
    auto * buffer = static_cast<struct v4l2_buffer *>(argument);
    if (buffer == nullptr || buffer->memory != V4L2_MEMORY_MMAP) {
      errno = EINVAL;
      return -1;
    }
    if (!streaming_ || frames_.empty()) {
      errno = EAGAIN;
      return -1;
    }
    int index = -1;
    for (size_t candidate = 0; candidate < queued_.size(); ++candidate) {
      if (queued_[candidate]) {
        index = static_cast<int>(candidate);
        break;
      }
    }
    if (index < 0) {
      errno = EAGAIN;
      return -1;
    }

    const bool inject_bad = bad_frame_every_ > 0 &&
      (static_cast<long>(sequence_) + 1) % bad_frame_every_ == 0;
    const std::vector<uint8_t> & payload =
      inject_bad ? bad_payload_ : frames_[next_frame_ % frames_.size()];
    const size_t length = std::min<size_t>(payload.size(), sizeimage_);
    std::memcpy(buffer_ + static_cast<size_t>(index) * sizeimage_, payload.data(), length);

    buffer->index = static_cast<uint32_t>(index);
    buffer->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer->memory = V4L2_MEMORY_MMAP;
    buffer->field = V4L2_FIELD_NONE;
    buffer->length = sizeimage_;
    buffer->m.offset = static_cast<uint32_t>(index) * sizeimage_;
    buffer->bytesused = static_cast<uint32_t>(length);
    buffer->sequence = sequence_++;
    buffer->flags = 0;
    struct timespec timestamp {};
    clock_gettime(CLOCK_MONOTONIC, &timestamp);
    buffer->timestamp.tv_sec = timestamp.tv_sec;
    buffer->timestamp.tv_usec = timestamp.tv_nsec / 1000;
    queued_[static_cast<size_t>(index)] = false;
    if (!inject_bad) {
      ++next_frame_;
    }
    return 0;
  }

  int query_control(void * argument)
  {
    auto * control = static_cast<struct v4l2_queryctrl *>(argument);
    if (control == nullptr) {
      errno = EINVAL;
      return -1;
    }
    const uint32_t id = control->id;
    const bool known = id == V4L2_CID_BRIGHTNESS || id == V4L2_CID_CONTRAST ||
      id == V4L2_CID_SATURATION || id == V4L2_CID_SHARPNESS || id == V4L2_CID_GAIN ||
      id == V4L2_CID_DO_WHITE_BALANCE || id == V4L2_CID_WHITE_BALANCE_TEMPERATURE ||
      id == V4L2_CID_EXPOSURE_AUTO || id == V4L2_CID_EXPOSURE_ABSOLUTE ||
      id == V4L2_CID_FOCUS_AUTO || id == V4L2_CID_FOCUS_ABSOLUTE;
    if (!known) {
      errno = EINVAL;
      return -1;
    }
    std::memset(control, 0, sizeof(*control));
    control->id = id;
    control->type = V4L2_CTRL_TYPE_INTEGER;
    std::snprintf(reinterpret_cast<char *>(control->name), sizeof(control->name),
      "virtual control %u", id);
    control->minimum = 0;
    control->maximum = (id == V4L2_CID_EXPOSURE_AUTO || id == V4L2_CID_FOCUS_AUTO ||
      id == V4L2_CID_DO_WHITE_BALANCE) ? 3 : 255;
    control->step = 1;
    control->default_value = 0;
    return 0;
  }

  // -- state ---------------------------------------------------------------

  mutable std::mutex mutex_;
  bool loaded_ = false;
  std::string device_path_ = "/dev/null";
  int fd_ = -1;

  std::vector<SourceFrame> frames_source_;
  std::vector<std::vector<uint8_t>> frames_;
  bool solid_mode_ = false;
  uint8_t solid_rgb_[3] = {255, 0, 0};
  std::vector<uint8_t> bad_payload_;

  int width_ = 640;
  int height_ = 480;
  uint32_t sizeimage_ = 0;
  uint32_t fps_ = 10;
  int bad_frame_every_ = 0;

  uint8_t * buffer_ = nullptr;
  size_t buffer_size_ = 0;
  uint32_t buffer_count_ = 0;
  std::vector<bool> queued_;
  size_t next_frame_ = 0;
  uint32_t sequence_ = 0;
  bool streaming_ = false;
};

}  // namespace

// ---------------------------------------------------------------------------
// Interposed libc entry points
// ---------------------------------------------------------------------------

extern "C" int open(const char * path, int flags, ...) __THROW
{
  int mode = 0;
  if ((flags & O_CREAT) != 0 || (flags & O_TMPFILE) == O_TMPFILE) {
    va_list arguments;
    va_start(arguments, flags);
    mode = va_arg(arguments, int);
    va_end(arguments);
  }
  const int fd = call_real_open(path, flags, mode);
  if (fd >= 0) {
    VirtualCamera::instance().note_open(path, fd);
  }
  return fd;
}

extern "C" int open64(const char * path, int flags, ...) __THROW
{
  int mode = 0;
  if ((flags & O_CREAT) != 0 || (flags & O_TMPFILE) == O_TMPFILE) {
    va_list arguments;
    va_start(arguments, flags);
    mode = va_arg(arguments, int);
    va_end(arguments);
  }
  const int fd = real_open64()(path, flags, mode);
  if (fd >= 0) {
    VirtualCamera::instance().note_open(path, fd);
  }
  return fd;
}

extern "C" int close(int fd) __THROW
{
  VirtualCamera::instance().note_close(fd);
  return real_close()(fd);
}

extern "C" int ioctl(int fd, unsigned long request, ...) __THROW
{
  void * argument = nullptr;
  va_list arguments;
  va_start(arguments, request);
  argument = va_arg(arguments, void *);
  va_end(arguments);
  if (VirtualCamera::instance().handles(fd)) {
    return VirtualCamera::instance().control(request, argument);
  }
  return real_ioctl()(fd, request, argument);
}

extern "C" void * mmap(void * address, size_t length, int protection, int flags,
  int fd, off_t offset) __THROW
{
  if (VirtualCamera::instance().handles(fd)) {
    return VirtualCamera::instance().map_buffer(length, offset);
  }
  return real_mmap()(address, length, protection, flags, fd, offset);
}
