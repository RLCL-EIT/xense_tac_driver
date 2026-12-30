#pragma once

#include <openssl/sha.h>
#include <xense_msgs/msg/calibration.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include "xense_tac_driver/client.hpp"

namespace xense_tac_driver
{
// The SDK requires a nonexistent directory. A private parent protects temporary
// data and keeps cleanup strictly separate from a user-requested persistent export.
class RuntimeExport
{
public:
  RuntimeExport(Client & client, std::filesystem::path directory)
  {
    if (directory.empty()) {
      auto pattern = (std::filesystem::temp_directory_path() / "xense-XXXXXX").string();
      if (!mkdtemp(pattern.data())) {
        throw std::runtime_error("cannot create private Xense calibration directory");
      }
      temporary_ = pattern;
      directory = temporary_ / "export";
    }
    path_ = directory / "runtime";
    try {
      client.export_runtime(directory.string());
    } catch (...) {
      cleanup();
      throw;
    }
  }

  RuntimeExport(const RuntimeExport &) = delete;
  RuntimeExport & operator=(const RuntimeExport &) = delete;
  ~RuntimeExport() {cleanup();}
  const std::filesystem::path & path() const {return path_;}

private:
  void cleanup() const
  {
    if (!temporary_.empty()) {
      std::error_code ignored;
      std::filesystem::remove_all(temporary_, ignored);
    }
  }
  std::filesystem::path temporary_, path_;
};

inline xense_msgs::msg::Calibration calibration_message(
  const std::filesystem::path & path, const std::string & side, const std::string & instance,
  const std::string & serial, bool capture_only)
{
  xense_msgs::msg::Calibration msg;
  msg.side = side;
  msg.serial = serial;
  msg.publisher_id = instance;
  msg.mode = capture_only ? "capture" : "rollout";
  msg.sdk_version = XENSE_DRIVER_SDK_VERSION;
  msg.driver_commit = DRIVER_COMMIT;
  const auto size = std::filesystem::file_size(path);
  if (!size || size > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("invalid Xense calibration size");
  }
  msg.size = size;
  msg.data.resize(size);
  std::ifstream input(path, std::ios::binary);
  input.exceptions(std::ios::badbit | std::ios::failbit);
  input.read(reinterpret_cast<char *>(msg.data.data()), size);
  unsigned char digest[SHA256_DIGEST_LENGTH];
  if (!SHA256(msg.data.data(), msg.data.size(), digest)) {
    throw std::runtime_error("cannot hash Xense calibration");
  }
  std::ostringstream hex;
  hex << std::hex << std::setfill('0');
  for (const auto byte : digest) {
    hex << std::setw(2) << static_cast<unsigned>(byte);
  }
  msg.sha256 = hex.str();
  return msg;
}
}  // namespace xense_tac_driver
