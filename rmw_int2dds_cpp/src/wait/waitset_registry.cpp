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

// Deliberately does not wait out cache_busy the way clean_caches does. The two
// are asymmetric because their callers are: clean_caches runs from the destroy
// path of some OTHER entity, which the rmw contract allows to happen while this
// wait set is in rmw_wait, so it has to wait out the sections that hold no lock.
// This one runs from rmw_destroy_wait_set, and rmw documents that function as
// "Thread-Safe | No" - a concurrent rmw_wait on the same wait set is caller
// error, so there is no legal cache_busy section to wait out.
void
waitset_registry_remove(WaitSetData * ws_data)
{
  std::lock_guard<std::mutex> lock(registry_mutex());
  wait_sets().erase(
    std::remove(wait_sets().begin(), wait_sets().end(), ws_data), wait_sets().end());
}

// Not wrapped in try/catch, though it is reached from extern "C" rmw entry
// points. The only things here that can throw are std::lock_guard and
// condition_variable::wait raising std::system_error, i.e. the OS refusing a
// mutex operation. Catching that would leave every wait set still holding
// conditions this call was supposed to detach, which is worse than terminating.
// It is also not what makes the C boundary exception-safe: nothing else in this
// package has a barrier either, and its containers can throw std::bad_alloc from
// far more places than this. The one catch in this file, in
// waitset_registry_add, is a different thing - it turns a recoverable insert
// failure into a return value so wait set creation aborts cleanly.
void
waitset_registry_clean_caches()
{
  std::lock_guard<std::mutex> lock(registry_mutex());
  for (auto * ws_data : wait_sets()) {
    std::unique_lock<std::mutex> ws_lock(ws_data->lock);
    // cache_busy never spans the blocking FFI wait, so this wait is short.
    ws_data->cache_cv.wait(ws_lock, [ws_data] {return !ws_data->cache_busy;});
    if (!ws_data->inuse) {
      waitset_detach_all(ws_data);
    }
    // inuse without cache_busy means the wait set is blocked inside
    // int2dds_waitset_wait_ex_ns with attachments and cache mirroring its
    // current entity set. The entity being destroyed cannot be in that set
    // (the rmw contract forbids destroying entities being waited on), so
    // there is nothing of it here to clean and skipping is safe.
  }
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
