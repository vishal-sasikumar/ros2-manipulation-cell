#include "manip_cell_skills/phase_runner.hpp"

#include <thread>

namespace manip_cell_skills
{

using Result = manip_cell_interfaces::action::PickPlace::Result;

DryRunPhaseRunner::DryRunPhaseRunner(std::chrono::duration<double> phase_time)
: phase_time_(phase_time)
{
}

PhaseResult DryRunPhaseRunner::run(
  std::uint8_t, const Goal &, const std::function<bool()> & should_stop)
{
  // Wait in short steps, so that a cancel request is noticed quickly.
  const auto end = std::chrono::steady_clock::now() + phase_time_;
  while (std::chrono::steady_clock::now() < end) {
    if (should_stop()) {
      return {Result::CANCELED, "stopped"};
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return {Result::SUCCESS, ""};
}

}  // namespace manip_cell_skills
