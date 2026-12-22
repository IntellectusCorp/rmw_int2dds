// Copyright 2024 Int2DDS Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "waitset_registry.hpp"  // NOLINT(build/include_subdir)

#include <algorithm>
#include <mutex>
#include <new>
#include <unordered_map>
#include <utility>
#include <vector>

#include "int2dds-ffi.h"  // NOLINT(build/include_subdir): vendored FFI header

namespace rmw_int2dds_cpp
{

namespace
{
std::mutex & registry_mutex()
{
  static std::mutex * m = new std::mutex();  // leaked on purpose: valid during static destruction
  return *m;
}
std::vector<WaitSetData *> & wait_sets()
{
  static std::vector<WaitSetData *> * v = new std::vector<WaitSetData *>();
  return *v;
}
std::vector<GuardConditionData *> & retired_guards()
{
  static std::vector<GuardConditionData *> * v = new std::vector<GuardConditionData *>();
  return *v;
}

// Guard -> wake guards of the wait sets waiting on it. A leaf lock: nothing
// else is taken while it is held except the core calls in guard_waiters_notify.
std::mutex & guard_waiters_mutex()
{
  static std::mutex * m = new std::mutex();  // leaked on purpose: valid during static destruction
  return *m;
}
using GuardWaiters =
  std::unordered_map<Int2DdsGuardCondition *, std::vector<Int2DdsGuardCondition *>>;
GuardWaiters & guard_waiters()
{
  static GuardWaiters * m = new GuardWaiters();
  return *m;
}
}  // namespace

bool
waitset_registry_add(WaitSetData * ws_data)
{
  std::lock_guard<std::mutex> lock(registry_mutex());
  try {
    wait_sets().push_back(ws_data);
  } catch (const std::bad_alloc &) {
    return false;  // report insert failure so the caller aborts wait-set creation
  }
  return true;
}

void
waitset_registry_remove(WaitSetData * ws_data)
{
  std::lock_guard<std::mutex> lock(registry_mutex());
  wait_sets().erase(
    std::remove(wait_sets().begin(), wait_sets().end(), ws_data), wait_sets().end());
}

void
waitset_registry_retire_guard(GuardConditionData * gc_data)
{
  std::lock_guard<std::mutex> lock(registry_mutex());
  retired_guards().push_back(gc_data);
}

void
waitset_registry_clean_caches()
{
  std::lock_guard<std::mutex> lock(registry_mutex());

  // Reclaiming needs every wait set lock held at once, since rmw_wait takes
  // the same lock before it sets inuse. Most calls have nothing to reclaim.
  const bool reclaiming = !retired_guards().empty();
  std::vector<std::unique_lock<std::mutex>> held;
  if (reclaiming) {
    held.reserve(wait_sets().size());
  }

  bool any_inuse = false;
  for (auto * ws_data : wait_sets()) {
    std::unique_lock<std::mutex> ws_lock(ws_data->lock);
    // cache_busy never spans the blocking FFI wait, so this wait is short.
    ws_data->cache_cv.wait(ws_lock, [ws_data] {return !ws_data->cache_busy;});
    if (!ws_data->inuse) {
      waitset_detach_all(ws_data);
    } else {
      // Blocked in the FFI wait: its attachments cannot be touched from here,
      // so the handles it holds have to stay valid.
      any_inuse = true;
    }
    if (reclaiming) {
      held.push_back(std::move(ws_lock));
    }
  }

  if (!reclaiming || any_inuse) {
    return;
  }

  // Nothing is inside rmw_wait and every wait set was just detached, so no
  // thread can still reach these records.
  for (auto * gc_data : retired_guards()) {
    if (gc_data->owns_guard_condition && gc_data->guard_condition != nullptr) {
      int2dds_guardcondition_delete(gc_data->guard_condition);
    }
    delete gc_data;
  }
  retired_guards().clear();
}

void
waitset_detach_all(WaitSetData * ws_data)
{
  for (const auto & entry : ws_data->attached_subscriptions) {
    data_waiter_remove(entry.second, ws_data->wake_guard);
  }
  ws_data->attached_subscriptions.clear();
  for (const auto & entry : ws_data->attached_conditions) {
    int2dds_waitset_detach_statuscondition(ws_data->waitset, entry.first);
  }
  for (const auto & entry : ws_data->attached_guards) {
    guard_waiter_remove(entry.first, ws_data->wake_guard);
    int2dds_waitset_detach_guardcondition(ws_data->waitset, entry.first);
  }
  ws_data->attached_conditions.clear();
  ws_data->attached_guards.clear();

  ws_data->cached_subscriptions.clear();
  ws_data->cached_guard_conditions.clear();
  ws_data->cached_services.clear();
  ws_data->cached_clients.clear();
  ws_data->cached_events.clear();
}

void
guard_waiter_add(Int2DdsGuardCondition * guard, Int2DdsGuardCondition * wake_guard)
{
  if (guard == nullptr || wake_guard == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(guard_waiters_mutex());
  auto & waiters = guard_waiters()[guard];
  if (std::find(waiters.begin(), waiters.end(), wake_guard) == waiters.end()) {
    waiters.push_back(wake_guard);
  }
}

void
guard_waiter_remove(Int2DdsGuardCondition * guard, Int2DdsGuardCondition * wake_guard)
{
  if (guard == nullptr || wake_guard == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(guard_waiters_mutex());
  auto it = guard_waiters().find(guard);
  if (it == guard_waiters().end()) {
    return;
  }
  auto & waiters = it->second;
  waiters.erase(std::remove(waiters.begin(), waiters.end(), wake_guard), waiters.end());
  if (waiters.empty()) {
    guard_waiters().erase(it);
  }
}

void
guard_waiters_notify(Int2DdsGuardCondition * guard)
{
  if (guard == nullptr) {
    return;
  }
  // Held across the trigger calls so a wait set being destroyed, which removes
  // its wake guard here before deleting it, never has it raised afterwards.
  std::lock_guard<std::mutex> lock(guard_waiters_mutex());
  auto it = guard_waiters().find(guard);
  if (it == guard_waiters().end()) {
    return;
  }
  for (auto * wake_guard : it->second) {
    (void)int2dds_guardcondition_set_trigger_value(wake_guard, true);
  }
}

void
data_waiter_add(
  SubscriptionData * sub_data, Int2DdsGuardCondition * wake_guard, bool attached_now)
{
  if (sub_data == nullptr || wake_guard == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(sub_data->data_waiters_mutex);
  auto & waiters = sub_data->data_waiters;
  if (std::find(waiters.begin(), waiters.end(), wake_guard) == waiters.end()) {
    waiters.push_back(wake_guard);
  }
  // Only an attach made now is known to own the core callback; a condition
  // attached earlier may have had its callback taken by another wait set since.
  sub_data->data_waiter_owner = attached_now ? wake_guard : nullptr;
  sub_data->data_waiters_to_wake.store(
    waiters.size() > 1 || sub_data->data_waiter_owner == nullptr);
}

void
data_waiter_remove(SubscriptionData * sub_data, Int2DdsGuardCondition * wake_guard)
{
  if (sub_data == nullptr || wake_guard == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(sub_data->data_waiters_mutex);
  auto & waiters = sub_data->data_waiters;
  waiters.erase(std::remove(waiters.begin(), waiters.end(), wake_guard), waiters.end());
  // The core clears the condition's callback on any detach, whoever owned it.
  sub_data->data_waiter_owner = nullptr;
  sub_data->data_waiters_to_wake.store(!waiters.empty());
}

void
data_waiters_notify(SubscriptionData * sub_data)
{
  if (sub_data == nullptr || !sub_data->data_waiters_to_wake.load()) {
    return;
  }
  // Held across the trigger calls, as in guard_waiters_notify.
  std::lock_guard<std::mutex> lock(sub_data->data_waiters_mutex);
  for (auto * wake_guard : sub_data->data_waiters) {
    if (wake_guard != sub_data->data_waiter_owner) {
      (void)int2dds_guardcondition_set_trigger_value(wake_guard, true);
    }
  }
}

}  // namespace rmw_int2dds_cpp
