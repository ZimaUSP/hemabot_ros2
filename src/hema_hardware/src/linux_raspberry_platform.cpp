// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "hema_hardware/raspberry_bicycle_io.hpp"

namespace hema_hardware
{

namespace
{

class LinuxRaspberryPlatform : public RaspberryPlatform
{
public:
  ~LinuxRaspberryPlatform() override
  {
    shutdown_impl();
  }

  bool configure(const RaspberryBicycleIoConfig & config) override
  {
    if (configured_) {
      return false;
    }
    config_ = config;
    period_ns_ = static_cast<std::uint64_t>(
      std::llround(1e9 / static_cast<double>(config_.pwm_frequency_hz)));
    if (period_ns_ == 0 || !configure_pwm(config_.left_pwm_channel) ||
      !configure_pwm(config_.right_pwm_channel))
    {
      shutdown();
      return false;
    }

    gpio_chip_fd_ = ::open(config_.gpio_chip.c_str(), O_RDWR | O_CLOEXEC);
    if (gpio_chip_fd_ < 0) {
      shutdown();
      return false;
    }
    left_reverse_fd_ = request_line(config_.left_reverse_gpio, GPIO_V2_LINE_FLAG_OUTPUT);
    right_reverse_fd_ = request_line(config_.right_reverse_gpio, GPIO_V2_LINE_FLAG_OUTPUT);
    left_brake_fd_ = request_line(config_.left_brake_gpio, GPIO_V2_LINE_FLAG_OUTPUT);
    right_brake_fd_ = request_line(config_.right_brake_gpio, GPIO_V2_LINE_FLAG_OUTPUT);
    left_hall_fd_ = request_line(
      config_.left_hall_gpio,
      GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING);
    right_hall_fd_ = request_line(
      config_.right_hall_gpio,
      GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING);
    if (left_reverse_fd_ < 0 || right_reverse_fd_ < 0 || left_brake_fd_ < 0 ||
      right_brake_fd_ < 0 || left_hall_fd_ < 0 || right_hall_fd_ < 0)
    {
      shutdown();
      return false;
    }
    configured_ = true;
    return write_outputs(0.0, 0.0, false, false, true);
  }

  bool write_outputs(
    double left_duty, double right_duty,
    bool left_reverse_high, bool right_reverse_high,
    bool brake_requested) override
  {
    if (!configured_ && gpio_chip_fd_ < 0) {
      return false;
    }
    const bool left_brake_high = config_.brake_active_low ?
      !brake_requested : brake_requested;
    const bool right_brake_high = config_.brake_active_low ?
      !brake_requested : brake_requested;

    // Direction and brake never change while a non-zero throttle is applied.
    if (!write_pwm(config_.left_pwm_channel, 0.0) ||
      !write_pwm(config_.right_pwm_channel, 0.0) ||
      !set_line(left_reverse_fd_, left_reverse_high) ||
      !set_line(right_reverse_fd_, right_reverse_high) ||
      !set_line(left_brake_fd_, left_brake_high) ||
      !set_line(right_brake_fd_, right_brake_high))
    {
      return false;
    }
    return write_pwm(config_.left_pwm_channel, left_duty) &&
           write_pwm(config_.right_pwm_channel, right_duty);
  }

  bool read_hall_events(HallEvents & events) override
  {
    return configured_ && drain_events(left_hall_fd_, events.left_rising_ns) &&
           drain_events(right_hall_fd_, events.right_rising_ns);
  }

  std::uint64_t monotonic_time_ns() const override
  {
    timespec value{};
    if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
      return 0;
    }
    return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
           static_cast<std::uint64_t>(value.tv_nsec);
  }

  void shutdown() override
  {
    shutdown_impl();
  }

private:
  void shutdown_impl()
  {
    if (period_ns_ > 0) {
      write_pwm(config_.left_pwm_channel, 0.0);
      write_pwm(config_.right_pwm_channel, 0.0);
    }
    if (left_brake_fd_ >= 0 && right_brake_fd_ >= 0) {
      const bool brake_high = !config_.brake_active_low;
      set_line(left_brake_fd_, brake_high);
      set_line(right_brake_fd_, brake_high);
    }
    disable_pwm(config_.left_pwm_channel);
    disable_pwm(config_.right_pwm_channel);
    close_fd(left_reverse_fd_);
    close_fd(right_reverse_fd_);
    close_fd(left_brake_fd_);
    close_fd(right_brake_fd_);
    close_fd(left_hall_fd_);
    close_fd(right_hall_fd_);
    close_fd(gpio_chip_fd_);
    configured_ = false;
    period_ns_ = 0;
  }

  static bool write_text(const std::filesystem::path & path, const std::string & value)
  {
    std::ofstream stream(path);
    stream << value;
    stream.flush();
    return stream.good();
  }

  std::filesystem::path pwm_path(int channel) const
  {
    return std::filesystem::path(config_.pwm_chip) / ("pwm" + std::to_string(channel));
  }

  bool configure_pwm(int channel)
  {
    const auto path = pwm_path(channel);
    if (!std::filesystem::exists(path)) {
      if (!write_text(
          std::filesystem::path(config_.pwm_chip) / "export",
          std::to_string(channel)))
      {
        return false;
      }
      for (int attempt = 0; attempt < 100 && !std::filesystem::exists(path); ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
    if (!std::filesystem::exists(path)) {
      return false;
    }
    write_text(path / "enable", "0");
    return write_text(path / "duty_cycle", "0") &&
           write_text(path / "period", std::to_string(period_ns_)) &&
           write_text(path / "duty_cycle", "0") &&
           write_text(path / "enable", "1");
  }

  bool write_pwm(int channel, double duty)
  {
    if (!std::isfinite(duty) || duty < 0.0 || duty > 1.0 || period_ns_ == 0) {
      return false;
    }
    const auto duty_ns = static_cast<std::uint64_t>(
      std::llround(static_cast<double>(period_ns_) * duty));
    return write_text(pwm_path(channel) / "duty_cycle", std::to_string(duty_ns));
  }

  void disable_pwm(int channel)
  {
    if (channel >= 0 && std::filesystem::exists(pwm_path(channel))) {
      write_text(pwm_path(channel) / "enable", "0");
    }
  }

  int request_line(int offset, std::uint64_t flags)
  {
    gpio_v2_line_request request{};
    request.offsets[0] = static_cast<std::uint32_t>(offset);
    request.num_lines = 1;
    request.config.flags = flags;
    std::strncpy(request.consumer, "hema_hardware", sizeof(request.consumer) - 1);
    if (::ioctl(gpio_chip_fd_, GPIO_V2_GET_LINE_IOCTL, &request) != 0) {
      return -1;
    }
    if ((flags & GPIO_V2_LINE_FLAG_EDGE_RISING) != 0) {
      const int current = ::fcntl(request.fd, F_GETFL, 0);
      if (current < 0 || ::fcntl(request.fd, F_SETFL, current | O_NONBLOCK) != 0) {
        ::close(request.fd);
        return -1;
      }
    }
    return request.fd;
  }

  static bool set_line(int fd, bool high)
  {
    gpio_v2_line_values values{};
    values.mask = 1;
    values.bits = high ? 1 : 0;
    return fd >= 0 && ::ioctl(fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) == 0;
  }

  static bool drain_events(int fd, std::vector<std::uint64_t> & timestamps)
  {
    while (true) {
      gpio_v2_line_event event{};
      const ssize_t size = ::read(fd, &event, sizeof(event));
      if (size == static_cast<ssize_t>(sizeof(event))) {
        timestamps.push_back(event.timestamp_ns);
        continue;
      }
      if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return true;
      }
      return false;
    }
  }

  static void close_fd(int & fd)
  {
    if (fd >= 0) {
      ::close(fd);
      fd = -1;
    }
  }

  RaspberryBicycleIoConfig config_;
  std::uint64_t period_ns_ = 0;
  int gpio_chip_fd_ = -1;
  int left_reverse_fd_ = -1;
  int right_reverse_fd_ = -1;
  int left_brake_fd_ = -1;
  int right_brake_fd_ = -1;
  int left_hall_fd_ = -1;
  int right_hall_fd_ = -1;
  bool configured_ = false;
};

}  // namespace

std::unique_ptr<RaspberryPlatform> make_linux_raspberry_platform()
{
  return std::make_unique<LinuxRaspberryPlatform>();
}

}  // namespace hema_hardware
