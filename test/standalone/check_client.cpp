#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <xense_tac_driver/client.hpp>

int main(int argc, char ** argv) try
{
  if (argc != 3 || std::string(argv[2]) != "--calibrate") {
    std::cerr << "Unload fingertip, then run check_client SERIAL --calibrate\n";
    return 2;
  }
  xense_tac_driver::Client sensor(argv[1]);
  if (sensor.calibrate([] {return false;})) {
    throw std::runtime_error("warm-up cancellation ignored");
  }
  sensor.calibrate();
  xense_tac_driver::Sample sample;
  std::vector<std::uint8_t> last;
  std::int64_t first = 0, previous = 0;
  unsigned accepted = 0, duplicates = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(40);
  const auto finite = [](const auto & values) {
    return std::all_of(values.begin(), values.end(), [](float v) {return std::isfinite(v);});
  };
  while (previous - first < 25000000000LL) {
    if (std::chrono::steady_clock::now() > deadline) {
      throw std::runtime_error("capture timed out");
    }
    if (!sensor.read(sample)) {
      ++duplicates;
      continue;
    }
    if (sample.timestamp_ns <= previous || sample.rectify.size() != 700 * 400 * 3 ||
        sample.rectify == last || sample.force.size() != 2100 || sample.force_norm.size() != 2100 ||
        sample.force_resultant.size() != 6 || !finite(sample.force) || !finite(sample.force_norm) ||
        !finite(sample.force_resultant)) {
      throw std::runtime_error("invalid or repeated sample");
    }
    if (!accepted++) {
      first = sample.timestamp_ns;
    }
    previous = sample.timestamp_ns;
    last = sample.rectify;
  }
  const double hz = (accepted - 1) * 1e9 / (previous - first);
  std::cout << "first_ns=" << first << " last_ns=" << previous << " accepted=" << accepted
            << " filtered=" << duplicates << " Hz=" << hz << '\n';
  return hz >= 28 && hz <= 32 ? 0 : 1;
} catch (const std::exception & error) {
  std::cerr << error.what() << '\n';
  return 1;
}
