// Offline-only substitute for the sensor interface, loaded in an isolated container.
#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>
#include "xense_tac_driver/client.hpp"

namespace xense_tac_driver
{
struct Client::Impl
{
  bool left;
  unsigned reads = 0;
};
Client::Client(const std::string & serial, bool)
: impl_(new Impl{serial == "TEST_LEFT"}) {}
Client::~Client() = default;
bool Client::calibrate(bool (*)()) {return true;}
void Client::export_runtime(const std::string & dir)
{
  if (!std::filesystem::create_directories(dir)) {
    throw std::runtime_error("mock refused existing export directory");
  }
  const std::size_t size = impl_->left ? 842848 : 842841;
  std::ofstream output(dir + "/runtime", std::ios::binary);
  for (std::size_t i = 0; i < size; ++i) {
    output.put(static_cast<char>((i + (impl_->left ? 0 : 1)) % 256));
  }
}
bool Client::read(Sample & sample)
{
  // Exercise Client::read returning false after deduplication, without slowing accepted frames.
  if (++impl_->reads % 5 == 0) {
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(33));
  sample.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  sample.rectify.resize(frame_bytes);
  sample.rectify[0] = static_cast<std::uint8_t>(impl_->reads - impl_->reads / 5 - 1);
  return true;
}
}  // namespace xense_tac_driver
