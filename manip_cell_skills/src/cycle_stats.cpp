#include "manip_cell_skills/cycle_stats.hpp"

#include "manip_cell_interfaces/action/pick_place.hpp"

namespace manip_cell_skills
{

using Result = manip_cell_interfaces::action::PickPlace::Result;

int CycleStats::Snapshot::count(std::uint8_t code) const
{
  const auto found = count_by_code.find(code);
  return found == count_by_code.end() ? 0 : found->second;
}

void CycleStats::record(std::uint8_t error_code, double cycle_time)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  ++data_.goals;
  ++data_.count_by_code[error_code];
  data_.last_code = error_code;
  if (error_code == Result::SUCCESS) {
    total_cycle_time_ += cycle_time;
    data_.last_cycle_time = cycle_time;
    data_.average_cycle_time = total_cycle_time_ / data_.count(error_code);
  }
}

CycleStats::Snapshot CycleStats::snapshot() const
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return data_;
}

}  // namespace manip_cell_skills
