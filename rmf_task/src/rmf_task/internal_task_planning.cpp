/*
 * Copyright (C) 2021 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#include "internal_task_planning.hpp"
#include <rmf_task/requests/ChargeBattery.hpp>

#include <optional>

namespace rmf_task {

// ============================================================================
void Candidates::update_map()
{
  for (auto it = _value_map.begin(); it != _value_map.end(); ++it)
  {
    const auto c = it->second.candidate;
    if (_candidate_map.size() <= c)
      _candidate_map.resize(c+1);

    _candidate_map[c] = it;
  }
}

// ============================================================================
Candidates::Candidates(Candidates::Map candidate_values)
: _value_map(std::move(candidate_values))
{
  update_map();
}

// ============================================================================
void Candidates::update_candidate(
  std::size_t candidate,
  State state,
  rmf_traffic::Time wait_until,
  State previous_state,
  bool require_charge_battery)
{
  const auto it = _candidate_map.at(candidate);
  _value_map.erase(it);
  _candidate_map[candidate] =
    _value_map.insert(
    {
      state.time().value(),
      Entry{
        candidate,
        state,
        wait_until,
        previous_state,
        require_charge_battery}
    });
}

// ============================================================================
rmf_traffic::Time Candidates::best_finish_time() const
{
  assert(!_value_map.empty());
  return _value_map.begin()->first;
}

// ============================================================================
Candidates::Range Candidates::best_candidates() const
{
  assert(!_value_map.empty());

  Range range;
  range.begin = _value_map.begin();
  auto it = range.begin;
  while (it->first == range.begin->first)
    ++it;

  range.end = it;
  return range;
}

// ============================================================================
Candidates& Candidates::operator=(const Candidates& other)
{
  _value_map = other._value_map;
  update_map();
  return *this;
}

// ============================================================================
Candidates::Candidates(const Candidates& other)
{
  _value_map = other._value_map;
  update_map();
}

// ============================================================================
std::shared_ptr<Candidates> Candidates::make(
  const rmf_traffic::Time start_time,
  const std::vector<State>& initial_states,
  const Constraints& constraints,
  const Parameters& parameters,
  const Task::Model& task_model,
  const TravelEstimator& travel_estimator,
  const std::string& planner_id,
  TaskPlanner::TaskPlannerError& error)
{
  // A task that an agent cannot estimate even with a full battery and no
  // battery drain cannot be reached by it at all (no route between its
  // waypoints). Turning drain off is not enough: estimates still reject a
  // state at or below threshold_soc, so the probe also starts full.
  Constraints no_drain = constraints;
  no_drain.drain_battery(false);
  const auto reachable = [&](const State& s) -> bool
  {
    State full = s;
    full.battery_soc(1.0);
    return task_model.estimate_finish(full, no_drain, travel_estimator)
      .has_value();
  };

  // Report unreachable only if no agent can reach the task; if any agent
  // could but lacks battery, report that battery error instead.
  std::size_t unreachable_agents = 0;
  std::optional<TaskPlanner::TaskPlannerError> battery_error;
  const auto battery_or_unreachable = [&](const State& s)
  {
    if (reachable(s))
      battery_error = TaskPlanner::TaskPlannerError::limited_capacity;
    else
      ++unreachable_agents;
  };

  Map initial_map;
  for (std::size_t i = 0; i < initial_states.size(); ++i)
  {
    const auto& state = initial_states[i];
    const auto finish = task_model.estimate_finish(
      state, constraints, travel_estimator);
    if (finish.has_value())
    {
      initial_map.insert({
          finish.value().finish_state().time().value(),
          Entry{
            i,
            finish.value().finish_state(),
            finish.value().wait_until(),
            state,
            false}});
    }
    else
    {
      auto charge_battery = requests::ChargeBattery::make(
        start_time,
        planner_id,
        start_time,
        nullptr,
        true);
      const auto battery_model = charge_battery->description()->make_model(
        start_time,
        parameters);
      auto battery_estimate =
        battery_model->estimate_finish(
        state, constraints, travel_estimator);
      if (battery_estimate.has_value())
      {
        auto new_finish = task_model.estimate_finish(
          battery_estimate.value().finish_state(),
          constraints,
          travel_estimator);
        if (new_finish.has_value())
        {
          initial_map.insert(
            {new_finish.value().finish_state().time().value(),
              Entry{
                i,
                new_finish.value().finish_state(),
                new_finish.value().wait_until(),
                state,
                true}});
        }
        else
        {
          battery_or_unreachable(state);
        }

      }
      else
      {
        // Control reaches here either if estimate_finish() was
        // called on initial state with full battery or low battery such that
        // agent is unable to make it back to the charger
        if (state.battery_soc() >= constraints.recharge_soc() - 1e-3)
          battery_or_unreachable(state);
        else
          battery_error = TaskPlanner::TaskPlannerError::low_battery;
      }
    }
  }

  if (initial_map.empty())
  {
    if (battery_error.has_value())
      error = *battery_error;
    else if (unreachable_agents > 0)
      error = TaskPlanner::TaskPlannerError::unreachable;
    return nullptr;
  }

  std::shared_ptr<Candidates> candidates(
    new Candidates(std::move(initial_map)));
  return candidates;
}

// ============================================================================
PendingTask::PendingTask(ConstRequestPtr request_,
  Task::ConstModelPtr model_,
  Candidates candidates_)
: request(std::move(request_)),
  model(std::move(model_)),
  candidates(candidates_)
{

}

// ============================================================================
std::shared_ptr<PendingTask> PendingTask::make(
  const rmf_traffic::Time start_time,
  const std::vector<rmf_task::State>& initial_states,
  const Constraints& constraints,
  const Parameters& parameters,
  const ConstRequestPtr request_,
  const TravelEstimator& travel_estimator,
  const std::string& planner_id,
  TaskPlanner::TaskPlannerError& error)
{
  const auto earliest_start_time = std::max(
    start_time,
    request_->booking()->earliest_start_time());
  const auto model = request_->description()->make_model(
    earliest_start_time, parameters);

  const auto candidates = Candidates::make(start_time, initial_states,
      constraints, parameters, *model, travel_estimator, planner_id, error);

  if (!candidates)
    return nullptr;

  std::shared_ptr<PendingTask> pending_task(
    new PendingTask(request_, model, *candidates));
  return pending_task;
}

} // namespace rmf_task
