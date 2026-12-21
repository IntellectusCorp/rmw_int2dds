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

#ifndef WAIT__WAITSET_REGISTRY_HPP_
#define WAIT__WAITSET_REGISTRY_HPP_

#include "rmw_int2dds_cpp/types.hpp"

namespace rmw_int2dds_cpp
{

bool waitset_registry_add(WaitSetData * ws_data);
void waitset_registry_remove(WaitSetData * ws_data);

// Detaches every cached condition from every registered wait set. Waits out
// the short sections where rmw_wait is reading or rebuilding a cache; a wait
// set blocked in the FFI wait is skipped, which is safe because its
// attachments then mirror the current entity set, which cannot contain an
// entity being destroyed. Entity destroy paths call this before freeing
// anything a wait set caches - condition handles as well as the entity data
// pointers the cache keys on - so no dangling entry survives a destroy.
void waitset_registry_clean_caches();

// Detaches all cached conditions of one wait set. Caller must have exclusive
// access to ws_data, either by holding ws_data->lock or by having set inuse.
void waitset_detach_all(WaitSetData * ws_data);

// Takes over a destroyed guard condition instead of freeing it: rclcpp
// destroys them while another executor thread is still scanning that set.
void waitset_registry_retire_guard(GuardConditionData * gc_data);

// A core guard condition calls back only the wait set that attached it last,
// so a guard waited on by two wait sets would wake just one of them. Every
// wait set therefore owns a private wake guard, registered here against each
// guard it waits on, and every place that raises a guard calls
// guard_waiters_notify so all of those wait sets wake.
void guard_waiter_add(Int2DdsGuardCondition * guard, Int2DdsGuardCondition * wake_guard);
void guard_waiter_remove(Int2DdsGuardCondition * guard, Int2DdsGuardCondition * wake_guard);
void guard_waiters_notify(Int2DdsGuardCondition * guard);

// The same for a subscription's StatusCondition, whose DATA_AVAILABLE the
// subscription's listener reports. attached_now tells whether the wait set has
// just attached the condition, which makes it the one the core calls back.
void data_waiter_add(
  SubscriptionData * sub_data, Int2DdsGuardCondition * wake_guard, bool attached_now);
void data_waiter_remove(SubscriptionData * sub_data, Int2DdsGuardCondition * wake_guard);
void data_waiters_notify(SubscriptionData * sub_data);

}  // namespace rmw_int2dds_cpp

#endif  // WAIT__WAITSET_REGISTRY_HPP_
