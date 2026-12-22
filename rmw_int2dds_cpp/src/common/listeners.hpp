// Copyright 2026 Int2DDS Project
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

#ifndef COMMON__LISTENERS_HPP_
#define COMMON__LISTENERS_HPP_

#include <array>
#include <mutex>

#include "rmw/event.h"
#include "rmw/event_callback_type.h"
#include "rmw/types.h"

#include "rmw_int2dds_cpp/types.hpp"

extern "C" {
struct Int2DdsDataWriterListener;
struct Int2DdsDataReaderListener;
}

namespace rmw_int2dds_cpp
{

/// The listener and mask to install on an entity's writer or reader, for the
/// create call and for later updates. Always enabled:
/// - PUBLICATION_MATCHED / SUBSCRIPTION_MATCHED: the listener keeps the matched
///   count, so count queries never read the core status, and the matched event
///   state (see EventState).
/// - a subscription's DATA_AVAILABLE: the reader raises that flag before any
///   listener runs and the listener does not clear it. That lets the
///   new-message slot count messages that arrive before a callback is
///   registered, which the registration then reports.
/// The other event statuses are added by enable_*_event and stay enabled.
void build_publisher_listener(
  PublisherData * pub_data, Int2DdsDataWriterListener * listener_out, uint32_t * mask_out);
void build_subscription_listener(
  SubscriptionData * sub_data, Int2DdsDataReaderListener * listener_out, uint32_t * mask_out);
void refresh_subscription_listener(SubscriptionData * sub_data);
void refresh_service_listener(ServiceData * srv_data);
void refresh_client_listener(ClientData * cli_data);

/// Index into PublisherData/SubscriptionData::event_states for an event type
/// the int2dds listener reports, or -1 for any other type.
int listener_event_index(rmw_event_type_t event_type);

/// Make the event guard of an event type track its status: create the guard,
/// enable the listener callback for the status, and raise the guard if the
/// status is already pending. Called by rmw_*_event_init for the event types
/// listener_event_index accepts.
rmw_ret_t enable_publisher_event(PublisherData * pub_data, rmw_event_type_t event_type);
rmw_ret_t enable_subscription_event(SubscriptionData * sub_data, rmw_event_type_t event_type);

/// Raise or lower an event guard, waking every wait set waiting on it. The
/// caller holds the owning entity's event_state_mutex.
void raise_event_guard(EventState & state);
void lower_event_guard(EventState & state);

/// Delete the event guards of an entity. Only after its writer or reader is
/// deleted, so no listener callback can raise them, and after the wait set
/// caches were cleaned, so no wait set still has them attached.
void delete_event_guards(std::array<EventState, kListenerEventStates> & states);

/// Store a user callback into a slot and flush the backlog (rmw semantics:
/// occurrences that fired before registration are delivered immediately).
/// A non-zero backlog_limit caps the flushed count.
void set_callback_slot(
  std::mutex & mutex,
  CallbackSlot & slot,
  rmw_event_callback_t callback,
  const void * user_data,
  size_t backlog_limit = 0);

}  // namespace rmw_int2dds_cpp

#endif  // COMMON__LISTENERS_HPP_
