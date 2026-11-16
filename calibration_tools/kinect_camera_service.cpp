// Copyright 2026 The RPent Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/registration.h>
#include <png.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/file.h>
#include <fcntl.h>
#include <cerrno>
#include <algorithm>
#include <cctype>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <csignal>
#include <memory>
#include <optional>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

std::atomic<bool> stop_requested{false};

void handle_signal(int) { stop_requested.store(true); }


// Acquire ownership before any libfreenect2 call can disturb a streaming device.
class DeviceLock {
 public:
  explicit DeviceLock(const std::string& serial) {
    if (serial.empty() || !std::all_of(serial.begin(), serial.end(),
        [](unsigned char c) { return std::isalnum(c) || c == '-' || c == '_'; }))
      throw std::runtime_error("invalid Kinect serial for device lock");
    const std::string path = "/tmp/rpent-kinect-" + serial + ".lock";
    fd_ = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd_ < 0) throw std::runtime_error("cannot open Kinect device lock");
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0) {
      ::close(fd_); fd_ = -1;
      throw std::runtime_error("Kinect is already owned by another camera service; reuse its endpoint");
    }
  }
  ~DeviceLock() { if (fd_ >= 0) ::close(fd_); }
  DeviceLock(const DeviceLock&) = delete;
  DeviceLock& operator=(const DeviceLock&) = delete;
 private:
  int fd_ = -1;
};

class SocketOwner {
 public:
  explicit SocketOwner(int fd) : fd_(fd) {}
  ~SocketOwner() { if (fd_ >= 0) ::close(fd_); }
  SocketOwner(const SocketOwner&) = delete;
  SocketOwner& operator=(const SocketOwner&) = delete;
  int get() const { return fd_; }
 private:
  int fd_;
};

std::string base64_encode(const std::vector<unsigned char>& bytes) {
  static constexpr char alphabet[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string result;
  result.reserve((bytes.size() + 2) / 3 * 4);
  for (size_t i = 0; i < bytes.size(); i += 3) {
    const uint32_t a = bytes[i];
    const uint32_t b = i + 1 < bytes.size() ? bytes[i + 1] : 0;
    const uint32_t c = i + 2 < bytes.size() ? bytes[i + 2] : 0;
    const uint32_t value = (a << 16) | (b << 8) | c;
    result.push_back(alphabet[(value >> 18) & 0x3f]);
    result.push_back(alphabet[(value >> 12) & 0x3f]);
    result.push_back(i + 1 < bytes.size() ? alphabet[(value >> 6) & 0x3f]
                                           : '=');
    result.push_back(i + 2 < bytes.size() ? alphabet[value & 0x3f] : '=');
  }
  return result;
}

struct PngWriter {
  std::vector<unsigned char> bytes;

  static void write_callback(png_structp png_ptr, png_bytep data, png_size_t length) {
    auto* writer = static_cast<PngWriter*>(png_get_io_ptr(png_ptr));
    writer->bytes.insert(writer->bytes.end(), data, data + length);
  }

  static void flush_callback(png_structp) {}
};

std::vector<unsigned char> encode_png(const unsigned char* bgrx, size_t source_width,
                                      size_t source_height, size_t stride,
                                      size_t width, size_t height, int rotate_deg) {
  PngWriter writer;
  png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
  if (!png) throw std::runtime_error("cannot create libpng write state");
  png_infop info = png_create_info_struct(png);
  if (!info) {
    png_destroy_write_struct(&png, nullptr);
    throw std::runtime_error("cannot create libpng info state");
  }
  if (setjmp(png_jmpbuf(png)) != 0) {
    png_destroy_write_struct(&png, &info);
    throw std::runtime_error("libpng failed to encode Kinect frame");
  }
  png_set_write_fn(png, &writer, &PngWriter::write_callback, &PngWriter::flush_callback);
  png_set_IHDR(png, info, static_cast<png_uint_32>(width), static_cast<png_uint_32>(height),
               8, PNG_COLOR_TYPE_RGB, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT,
               PNG_FILTER_TYPE_DEFAULT);
  png_set_compression_level(png, 1);
  png_write_info(png, info);
  std::vector<unsigned char> row(width * 3);
  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      size_t source_x = 0;
      size_t source_y = 0;
      if (rotate_deg == 90) {
        source_x = source_width - 1 - y * source_width / height;
        source_y = x * source_height / width;
      } else if (rotate_deg == 180) {
        source_x = source_width - 1 - x * source_width / width;
        source_y = source_height - 1 - y * source_height / height;
      } else if (rotate_deg == 270) {
        source_x = y * source_width / height;
        source_y = source_height - 1 - x * source_height / width;
      } else {
        source_x = x * source_width / width;
        source_y = y * source_height / height;
      }
      const unsigned char* source = bgrx + source_y * stride;
      const unsigned char* pixel = source + 4 * source_x;
      row[3 * x] = pixel[2];
      row[3 * x + 1] = pixel[1];
      row[3 * x + 2] = pixel[0];
    }
    png_write_row(png, row.data());
  }
  png_write_end(png, info);
  png_destroy_write_struct(&png, &info);
  return writer.bytes;
}

std::vector<unsigned char> encode_depth_png(const float* depth_mm, size_t source_width,
                                            size_t source_height, size_t source_stride,
                                            size_t width, size_t height, int rotate_deg) {
  PngWriter writer;
  png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
  if (!png) throw std::runtime_error("cannot create depth PNG write state");
  png_infop info = png_create_info_struct(png);
  if (!info) {
    png_destroy_write_struct(&png, nullptr);
    throw std::runtime_error("cannot create depth PNG info state");
  }
  if (setjmp(png_jmpbuf(png)) != 0) {
    png_destroy_write_struct(&png, &info);
    throw std::runtime_error("libpng failed to encode Kinect depth");
  }
  png_set_write_fn(png, &writer, &PngWriter::write_callback, &PngWriter::flush_callback);
  png_set_IHDR(png, info, static_cast<png_uint_32>(width), static_cast<png_uint_32>(height),
               16, PNG_COLOR_TYPE_GRAY, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT,
               PNG_FILTER_TYPE_DEFAULT);
  png_set_compression_level(png, 1);
  png_write_info(png, info);
  std::vector<uint16_t> row(width);
  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      size_t source_x = 0;
      size_t source_y = 0;
      if (rotate_deg == 90) {
        source_x = source_width - 1 - y * source_width / height;
        source_y = x * source_height / width;
      } else if (rotate_deg == 180) {
        source_x = source_width - 1 - x * source_width / width;
        source_y = source_height - 1 - y * source_height / height;
      } else if (rotate_deg == 270) {
        source_x = y * source_width / height;
        source_y = source_height - 1 - x * source_height / width;
      } else {
        source_x = x * source_width / width;
        source_y = y * source_height / height;
      }
      const float value = depth_mm[source_y * source_stride + source_x];
      const uint16_t millimeters =
          std::isfinite(value) && value >= 200.0f && value <= 10000.0f
              ? static_cast<uint16_t>(std::lround(value))
              : 0;
      row[x] = htons(millimeters);
    }
    png_write_row(png, reinterpret_cast<png_bytep>(row.data()));
  }
  png_write_end(png, info);
  png_destroy_write_struct(&png, &info);
  return writer.bytes;
}

struct Snapshot {
  std::string serial;
  double host_received_s = 0.0;
  uint32_t frame_number = 0;
  double camera_timestamp_ms = 0.0;
  size_t width = 0;
  size_t height = 0;
  int rotate_deg = 0;
  float fx = 0.0f;
  float fy = 0.0f;
  float cx = 0.0f;
  float cy = 0.0f;
  std::vector<unsigned char> png;
  std::vector<unsigned char> depth_png;
};

class KinectStream {
 public:
  KinectStream(std::string requested_serial, size_t output_width, size_t output_height,
               double publish_fps, int rotate_deg)
      : requested_serial_(std::move(requested_serial)),
        output_width_(output_width),
        output_height_(output_height),
        publish_interval_s_(1.0 / publish_fps),
        rotate_deg_(rotate_deg),
        context_(),
        pipeline_() {
    if (context_.enumerateDevices() == 0) throw std::runtime_error("no Kinect v2 device found");
    if (requested_serial_.empty()) requested_serial_ = context_.getDefaultDeviceSerialNumber();
    device_ = context_.openDevice(requested_serial_, &pipeline_);
    if (!device_) throw std::runtime_error("failed to open Kinect v2");
    serial_ = device_->getSerialNumber();
    listener_ = std::make_unique<libfreenect2::SyncMultiFrameListener>(
        libfreenect2::Frame::Color | libfreenect2::Frame::Ir | libfreenect2::Frame::Depth);
    device_->setColorFrameListener(listener_.get());
    device_->setIrAndDepthFrameListener(listener_.get());
    if (!device_->startStreams(true, true)) throw std::runtime_error("failed to start Kinect RGB-D stream");
    // libfreenect2 fills the factory intrinsics when the RGB stream starts.
    const auto params = device_->getColorCameraParams();
    fx_ = params.fx;
    fy_ = params.fy;
    cx_ = params.cx;
    cy_ = params.cy;
    registration_ = std::make_unique<libfreenect2::Registration>(
        device_->getIrCameraParams(), params);
    capture_thread_ = std::thread(&KinectStream::capture_loop, this);
  }

  ~KinectStream() { close(); }

  Snapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_) throw std::runtime_error("no fresh Kinect frame");
    const double age = now_seconds() - latest_->host_received_s;
    if (age < 0.0 || age > 0.5) throw std::runtime_error("no fresh Kinect frame");
    return *latest_;
  }

  void close() {
    if (closed_.exchange(true)) return;
    // Let the bounded waitForNewFrame return while streams are still active;
    // stopping first can leave the listener blocked during USB teardown.
    if (capture_thread_.joinable()) capture_thread_.join();
    if (device_) device_->stop();
    listener_.reset();
    if (device_) {
      device_->close();
      device_ = nullptr;
    }
  }

 private:
  static double now_seconds() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  }

  void capture_loop() {
    libfreenect2::FrameMap frames;
    double last_published = -1e9;
    while (!stop_requested.load() && !closed_.load()) {
      if (!listener_->waitForNewFrame(frames, 3000)) continue;
      auto color_it = frames.find(libfreenect2::Frame::Color);
      auto depth_it = frames.find(libfreenect2::Frame::Depth);
      if (color_it != frames.end() && depth_it != frames.end() && color_it->second &&
          depth_it->second && color_it->second->data && depth_it->second->data) {
        libfreenect2::Frame* frame = color_it->second;
        libfreenect2::Frame* depth = depth_it->second;
        const double now = now_seconds();
        if (now - last_published < publish_interval_s_) {
          listener_->release(frames);
          continue;
        }
        last_published = now;
        try {
          Snapshot snapshot;
          snapshot.serial = serial_;
          snapshot.host_received_s = now_seconds();
          snapshot.frame_number = frame->sequence;
          snapshot.camera_timestamp_ms = static_cast<double>(frame->timestamp) * 0.125;
          snapshot.width = output_width_;
          snapshot.height = output_height_;
          snapshot.rotate_deg = rotate_deg_;
          const bool quarter_turn = rotate_deg_ == 90 || rotate_deg_ == 270;
          const float rotated_width = quarter_turn ? frame->height : frame->width;
          const float rotated_height = quarter_turn ? frame->width : frame->height;
          const float scale_x = static_cast<float>(output_width_) / rotated_width;
          const float scale_y = static_cast<float>(output_height_) / rotated_height;
          if (rotate_deg_ == 90) {
            snapshot.fx = fy_ * scale_x;
            snapshot.fy = fx_ * scale_y;
            snapshot.cx = cy_ * scale_x;
            snapshot.cy = (frame->width - 1 - cx_) * scale_y;
          } else if (rotate_deg_ == 180) {
            snapshot.fx = fx_ * scale_x;
            snapshot.fy = fy_ * scale_y;
            snapshot.cx = (frame->width - 1 - cx_) * scale_x;
            snapshot.cy = (frame->height - 1 - cy_) * scale_y;
          } else if (rotate_deg_ == 270) {
            snapshot.fx = fy_ * scale_x;
            snapshot.fy = fx_ * scale_y;
            snapshot.cx = (frame->height - 1 - cy_) * scale_x;
            snapshot.cy = cx_ * scale_y;
          } else {
            snapshot.fx = fx_ * scale_x;
            snapshot.fy = fy_ * scale_y;
            snapshot.cx = cx_ * scale_x;
            snapshot.cy = cy_ * scale_y;
          }
          snapshot.png = encode_png(frame->data, frame->width, frame->height,
                                    frame->width * frame->bytes_per_pixel,
                                    output_width_, output_height_, rotate_deg_);
          libfreenect2::Frame undistorted(512, 424, 4);
          libfreenect2::Frame registered(512, 424, 4);
          libfreenect2::Frame bigdepth(1920, 1082, 4);
          registration_->apply(frame, depth, &undistorted, &registered, true, &bigdepth);
          const float* color_depth = reinterpret_cast<const float*>(bigdepth.data) + 1920;
          snapshot.depth_png = encode_depth_png(color_depth, 1920, 1080, 1920,
                                                output_width_, output_height_, rotate_deg_);
          snapshot.host_received_s = now_seconds();
          std::lock_guard<std::mutex> lock(mutex_);
          latest_ = std::move(snapshot);
        } catch (const std::exception& error) {
          std::cerr << "Kinect frame encode failed: " << error.what() << std::endl;
        }
      }
      listener_->release(frames);
    }
  }

  std::string requested_serial_;
  size_t output_width_;
  size_t output_height_;
  double publish_interval_s_;
  int rotate_deg_;
  std::string serial_;
  float fx_ = 0.0f;
  float fy_ = 0.0f;
  float cx_ = 0.0f;
  float cy_ = 0.0f;
  libfreenect2::Freenect2 context_;
  libfreenect2::CpuPacketPipeline pipeline_;
  libfreenect2::Freenect2Device* device_ = nullptr;
  std::unique_ptr<libfreenect2::SyncMultiFrameListener> listener_;
  std::unique_ptr<libfreenect2::Registration> registration_;
  std::thread capture_thread_;
  mutable std::mutex mutex_;
  std::optional<Snapshot> latest_;
  std::atomic<bool> closed_{false};
};

std::string snapshot_json(const Snapshot& frame) {
  std::ostringstream body;
  body << std::setprecision(17);
  body << "{\"serial\":\"" << frame.serial << "\","
       << "\"host_received_s\":" << frame.host_received_s << ","
       << "\"frame_number\":" << frame.frame_number << ","
       << "\"camera_timestamp_ms\":" << frame.camera_timestamp_ms << ","
       << "\"timestamp_domain\":\"kinect_v2\","
       << "\"rotate_deg\":" << frame.rotate_deg << ","
       << "\"optical_frame\":\"kinect_color_rotated_" << frame.rotate_deg << "\","
       << "\"intrinsics_source\":\"factory_pinhole_no_distortion_coefficients\","
       << "\"intrinsics_pixel_transform\":\"flip_y\","
       << "\"width\":" << frame.width << ",\"height\":" << frame.height << ","
       << "\"K\":[[" << frame.fx << ",0," << frame.cx << "],[0," << frame.fy
       << "," << frame.cy << "],[0,0,1]],"
       << "\"distortion_model\":\"kinect_factory\",\"distortion\":[],"
       << "\"depth_aligned_to_color\":true,\"depth_scale\":0.001,"
       << "\"depth_png_b64\":\"" << base64_encode(frame.depth_png) << "\","
       << "\"png_b64\":\"" << base64_encode(frame.png) << "\"}";
  return body.str();
}

bool send_all(int fd, const std::string& data) {
  size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t count = send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (count <= 0) return false;
    sent += static_cast<size_t>(count);
  }
  return true;
}

int open_server(int port) {
  const int server_fd = socket(AF_INET, SOCK_STREAM, 0);
  if (server_fd < 0) throw std::runtime_error("cannot create Kinect HTTP socket");
  int reuse = 1;
  setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  timeval timeout{1, 0};
  setsockopt(server_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = htons(static_cast<uint16_t>(port));
  if (bind(server_fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0 ||
      listen(server_fd, 8) < 0) {
    close(server_fd);
    throw std::runtime_error("cannot bind Kinect HTTP socket");
  }
  return server_fd;
}

void serve(KinectStream& stream, int server_fd, int port) {
  std::cerr << "Kinect camera service http://127.0.0.1:" << port << "/raw/base"
            << std::endl;
  while (!stop_requested.load()) {
    const int client = accept(server_fd, nullptr, nullptr);
    if (client < 0) continue;
    timeval client_timeout{1, 0};
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &client_timeout, sizeof(client_timeout));
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &client_timeout, sizeof(client_timeout));
    char request[1024]{};
    const ssize_t received = recv(client, request, sizeof(request) - 1, 0);
    std::string response;
    if (received > 0 && std::string(request, static_cast<size_t>(received)).find("GET /raw/base ") == 0) {
      try {
        const std::string body = snapshot_json(stream.snapshot());
        response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: " +
                   std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
      } catch (const std::exception& error) {
        const std::string body = std::string("{\"error\":\"") + error.what() + "\"}";
        response = "HTTP/1.1 503 Service Unavailable\r\nContent-Type: application/json\r\nContent-Length: " +
                   std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
      }
    } else {
      const std::string body = "{\"error\":\"unknown camera endpoint\"}";
      response = "HTTP/1.1 404 Not Found\r\nContent-Type: application/json\r\nContent-Length: " +
                 std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
    }
    send_all(client, response);
    close(client);
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string serial;
  int port = 8766;
  size_t output_width = 960;
  size_t output_height = 540;
  double publish_fps = 10.0;
  int rotate_deg = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--serial" && i + 1 < argc) serial = argv[++i];
    else if (arg == "--port" && i + 1 < argc) port = std::stoi(argv[++i]);
    else if (arg == "--width" && i + 1 < argc) output_width = static_cast<size_t>(std::stoul(argv[++i]));
    else if (arg == "--height" && i + 1 < argc) output_height = static_cast<size_t>(std::stoul(argv[++i]));
    else if (arg == "--publish-fps" && i + 1 < argc) publish_fps = std::stod(argv[++i]);
    else if (arg == "--rotate-deg" && i + 1 < argc) rotate_deg = std::stoi(argv[++i]);
    else if (arg == "--help") {
      std::cout << "Usage: kinect_camera_service --serial SERIAL [--port PORT] [--width PX] [--height PX] [--publish-fps FPS] [--rotate-deg 0|90|180|270]\n";
      return 0;
    } else {
      std::cerr << "Unknown argument: " << arg << std::endl;
      return 2;
    }
  }
  if (serial.empty() || port < 1 || port > 65535 || output_width == 0 || output_height == 0 ||
      !(publish_fps > 0.0 && publish_fps <= 30.0) ||
      (rotate_deg != 0 && rotate_deg != 90 && rotate_deg != 180 && rotate_deg != 270)) {
    std::cerr << "--serial is required, --port must be 1..65535, output size must be positive, publish FPS must be 0..30, and rotation must be 0/90/180/270\n";
    return 2;
  }
  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);
  try {
    DeviceLock device_lock(serial);
    SocketOwner server(open_server(port));
    KinectStream stream(serial, output_width, output_height, publish_fps, rotate_deg);
    serve(stream, server.get(), port);
    stream.close();
  } catch (const std::exception& error) {
    std::cerr << "Kinect camera service failed: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
