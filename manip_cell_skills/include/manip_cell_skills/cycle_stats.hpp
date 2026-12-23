#pragma once

#include <cstdint>
#include <map>
#include <mutex>

namespace manip_cell_skills
{

/// Counts how goals ended. The worker thread writes to it while the main
/// thread reads from it, so every function takes the lock.
class CycleStats
{
public:
  struct Snapshot
  {
    std::map<std::uint8_t, int> count_by_code;  // key: error code of the result
    int goals{0};
    std::uint8_t last_code{0};
    double last_cycle_time{0.0};     // seconds, successful goals only
    double average_cycle_time{0.0};  // seconds, successful goals only

    /// Return how many goals ended with this error code.
    int count(std::uint8_t code) const;
  };

  void record(std::uint8_t error_code, double cycle_time);

  /// Return a copy, so the caller can read it without holding the lock.
  Snapshot snapshot() const;

private:
  mutable std::mutex mutex_;
  Snapshot data_;
  double total_cycle_time_{0.0};
};

}  // namespace manip_cell_skills
