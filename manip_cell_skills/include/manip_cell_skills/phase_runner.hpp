#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>

#include "manip_cell_interfaces/action/pick_place.hpp"

namespace manip_cell_skills
{

/// How one phase ended, using the error codes from PickPlace.action.
struct PhaseResult
{
  std::uint8_t error_code;
  std::string message;
};

/// Carries out one phase (approach, grasp, lift or place) of a goal.
class PhaseRunner
{
public:
  using Goal = manip_cell_interfaces::action::PickPlace::Goal;

  virtual ~PhaseRunner() = default;

  /// Run one phase. Stop early if should_stop() returns true.
  virtual PhaseResult run(
    std::uint8_t phase, const Goal & goal, const std::function<bool()> & should_stop) = 0;
};

/// Only waits, without moving a robot. The MoveIt version replaces it later.
class DryRunPhaseRunner : public PhaseRunner
{
public:
  explicit DryRunPhaseRunner(std::chrono::duration<double> phase_time);

  PhaseResult run(
    std::uint8_t phase, const Goal & goal, const std::function<bool()> & should_stop) override;

private:
  std::chrono::duration<double> phase_time_;
};

}  // namespace manip_cell_skills
