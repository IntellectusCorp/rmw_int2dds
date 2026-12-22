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

#include "listeners.hpp"  // NOLINT(build/include_subdir)

#include <mutex>

#include "rmw/error_handling.h"

#include "int2dds-ffi.h"  // NOLINT(build/include_subdir)
#include "../wait/waitset_registry.hpp"  // NOLINT(build/include)

namespace rmw_int2dds_cpp
{

namespace
{

uint32_t
listener_event_status_mask(rmw_event_type_t event_type)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_LOST:
      return INT2DDS_STATUS_LIVELINESS_LOST;
    case RMW_EVENT_OFFERED_DEADLINE_MISSED:
      return INT2DDS_STATUS_OFFERED_DEADLINE_MISSED;
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
      return INT2DDS_STATUS_OFFERED_INCOMPATIBLE_QOS;
    case RMW_EVENT_LIVELINESS_CHANGED:
      return INT2DDS_STATUS_LIVELINESS_CHANGED;
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED:
      return INT2DDS_STATUS_REQUESTED_DEADLINE_MISSED;
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE:
      return INT2DDS_STATUS_REQUESTED_INCOMPATIBLE_QOS;
    case RMW_EVENT_MESSAGE_LOST:
      return INT2DDS_STATUS_SAMPLE_LOST;
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_PUBLICATION_MATCHED:
      return INT2DDS_STATUS_PUBLICATION_MATCHED;
    case RMW_EVENT_SUBSCRIPTION_MATCHED:
      return INT2DDS_STATUS_SUBSCRIPTION_MATCHED;
#endif
    default:
      return 0;
  }
}

// Report one occurrence to the user callback and raise the guard rmw_wait waits
// on. The caller holds the entity's event_state_mutex.
void
trigger_event(EventState & state)
{
  if (state.callback != nullptr) {
    state.callback(state.user_data, 1);
  }
  raise_event_guard(state);
}

// Listener update of a status made of a total count and its change.
template<typename EntityData>
void
update_total_status(
  EntityData * data, rmw_event_type_t event_type, int32_t total_count, int32_t total_count_change)
{
  if (data == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(data->event_state_mutex);
  EventState & state = data->event_states[listener_event_index(event_type)];
  state.total_count = total_count;
  state.total_count_change += total_count_change;
  state.changed = true;
  trigger_event(state);
}

// Listener update of an incompatible QoS status.
template<typename EntityData>
void
update_incompatible_qos_status(
  EntityData * data, rmw_event_type_t event_type, int32_t total_count, int32_t total_count_change,
  Int2DdsQosPolicyId last_policy_id)
{
  if (data == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(data->event_state_mutex);
  EventState & state = data->event_states[listener_event_index(event_type)];
  state.last_policy_id = static_cast<int32_t>(last_policy_id);
  state.total_count = total_count;
  state.total_count_change += total_count_change;
  state.changed = true;
  trigger_event(state);
}

// Listener update of a matched status. The matched listener is attached when
// the entity is created, so it also keeps the matched count for the count query.
template<typename EntityData>
void
update_matched_status(
  EntityData * data, rmw_event_type_t event_type, int32_t total_count, int32_t total_count_change,
  int32_t current_count, int32_t current_count_change)
{
  if (data == nullptr) {
    return;
  }
  {
    std::lock_guard<std::mutex> count_lock(data->matched_count_mutex);
    data->matched_current = current_count > 0 ? static_cast<size_t>(current_count) : 0u;
  }
  std::lock_guard<std::mutex> lock(data->event_state_mutex);
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
  EventState & state = data->event_states[listener_event_index(event_type)];
  state.total_count = total_count;
  state.total_count_change += total_count_change;
  state.current_count = current_count;
  state.current_count_change += current_count_change;
  state.changed = true;
  trigger_event(state);
#else
  (void)event_type;
  (void)total_count;
  (void)total_count_change;
  (void)current_count_change;
#endif
}

#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
constexpr rmw_event_type_t kPublicationMatched = RMW_EVENT_PUBLICATION_MATCHED;
constexpr rmw_event_type_t kSubscriptionMatched = RMW_EVENT_SUBSCRIPTION_MATCHED;
#else
constexpr rmw_event_type_t kPublicationMatched = RMW_EVENT_INVALID;
constexpr rmw_event_type_t kSubscriptionMatched = RMW_EVENT_INVALID;
#endif

void
fire_slot(std::mutex & mutex, CallbackSlot & slot)
{
  std::lock_guard<std::mutex> lock(mutex);
  if (slot.callback != nullptr) {
    slot.callback(slot.user_data, 1);
  } else {
    slot.unread++;
  }
}

// All trampolines run on int2dds listener threads (not the ROS executor).
extern "C" {

// --- DataReader (subscription) trampolines ---

void
on_sub_data_available(Int2DdsDataReader * /*reader*/, Int2DdsUserContext user_context)
{
  auto * sub_data = static_cast<SubscriptionData *>(user_context);
  if (sub_data == nullptr) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(sub_data->listener_mutex);
    CallbackSlot & slot = sub_data->new_message_slot;
    if (slot.callback != nullptr) {
      slot.callback(slot.user_data, 1);
    } else {
      slot.unread++;
    }
  }
  // Wake the wait sets waiting on this subscription that the core does not.
  data_waiters_notify(sub_data);
}

void
on_sub_matched(
  Int2DdsDataReader * /*reader*/,
  const Int2DdsSubscriptionMatchedStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_matched_status(
      static_cast<SubscriptionData *>(user_context), kSubscriptionMatched,
      status->total_count, status->total_count_change,
      status->current_count, status->current_count_change);
  }
}

void
on_sub_requested_deadline_missed(
  Int2DdsDataReader * /*reader*/,
  const Int2DdsRequestedDeadlineMissedStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_total_status(
      static_cast<SubscriptionData *>(user_context), RMW_EVENT_REQUESTED_DEADLINE_MISSED,
      status->total_count, status->total_count_change);
  }
}

void
on_sub_requested_incompatible_qos(
  Int2DdsDataReader * /*reader*/,
  const Int2DdsRequestedIncompatibleQosStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_incompatible_qos_status(
      static_cast<SubscriptionData *>(user_context), RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE,
      status->total_count, status->total_count_change, status->last_policy_id);
  }
}

void
on_sub_sample_lost(
  Int2DdsDataReader * /*reader*/,
  const Int2DdsSampleLostStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_total_status(
      static_cast<SubscriptionData *>(user_context), RMW_EVENT_MESSAGE_LOST,
      status->total_count, status->total_count_change);
  }
}

void
on_sub_liveliness_changed(
  Int2DdsDataReader * /*reader*/,
  const Int2DdsLivelinessChangedStatus * status,
  Int2DdsUserContext user_context)
{
  auto * sub_data = static_cast<SubscriptionData *>(user_context);
  if (sub_data == nullptr || status == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(sub_data->event_state_mutex);
  EventState & state =
    sub_data->event_states[listener_event_index(RMW_EVENT_LIVELINESS_CHANGED)];
  state.total_count = status->alive_count;
  state.current_count = status->not_alive_count;
  state.total_count_change += status->alive_count_change;
  state.current_count_change += status->not_alive_count_change;
  state.changed = true;
  trigger_event(state);
}

// --- DataWriter (publisher) trampolines ---

void
on_pub_matched(
  Int2DdsDataWriter * /*writer*/,
  const Int2DdsPublicationMatchedStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_matched_status(
      static_cast<PublisherData *>(user_context), kPublicationMatched,
      status->total_count, status->total_count_change,
      status->current_count, status->current_count_change);
  }
}

void
on_pub_offered_deadline_missed(
  Int2DdsDataWriter * /*writer*/,
  const Int2DdsOfferedDeadlineMissedStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_total_status(
      static_cast<PublisherData *>(user_context), RMW_EVENT_OFFERED_DEADLINE_MISSED,
      status->total_count, status->total_count_change);
  }
}

void
on_pub_offered_incompatible_qos(
  Int2DdsDataWriter * /*writer*/,
  const Int2DdsOfferedIncompatibleQosStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_incompatible_qos_status(
      static_cast<PublisherData *>(user_context), RMW_EVENT_OFFERED_QOS_INCOMPATIBLE,
      status->total_count, status->total_count_change, status->last_policy_id);
  }
}

void
on_pub_liveliness_lost(
  Int2DdsDataWriter * /*writer*/,
  const Int2DdsLivelinessLostStatus * status,
  Int2DdsUserContext user_context)
{
  if (status != nullptr) {
    update_total_status(
      static_cast<PublisherData *>(user_context), RMW_EVENT_LIVELINESS_LOST,
      status->total_count, status->total_count_change);
  }
}

// --- Service/client request/response readers (data available only) ---

void
on_service_data_available(Int2DdsDataReader * /*reader*/, Int2DdsUserContext user_context)
{
  auto * srv_data = static_cast<ServiceData *>(user_context);
  if (srv_data != nullptr) {
    fire_slot(srv_data->listener_mutex, srv_data->new_request_slot);
  }
}

void
on_client_data_available(Int2DdsDataReader * /*reader*/, Int2DdsUserContext user_context)
{
  auto * cli_data = static_cast<ClientData *>(user_context);
  if (cli_data != nullptr) {
    fire_slot(cli_data->listener_mutex, cli_data->new_response_slot);
  }
}

}  // extern "C"

void
fill_publisher_listener(PublisherData * pub_data, Int2DdsDataWriterListener * listener)
{
  *listener = Int2DdsDataWriterListener{};
  listener->on_publication_matched = on_pub_matched;
  listener->on_offered_deadline_missed = on_pub_offered_deadline_missed;
  listener->on_offered_incompatible_qos = on_pub_offered_incompatible_qos;
  listener->on_liveliness_lost = on_pub_liveliness_lost;
  listener->user_context = pub_data;
}

void
fill_subscription_listener(SubscriptionData * sub_data, Int2DdsDataReaderListener * listener)
{
  *listener = Int2DdsDataReaderListener{};
  listener->on_data_available = on_sub_data_available;
  listener->on_subscription_matched = on_sub_matched;
  listener->on_requested_deadline_missed = on_sub_requested_deadline_missed;
  listener->on_requested_incompatible_qos = on_sub_requested_incompatible_qos;
  listener->on_sample_lost = on_sub_sample_lost;
  listener->on_liveliness_changed = on_sub_liveliness_changed;
  listener->user_context = sub_data;
}

// Create the guard of an event type if it does not exist yet, raised when the
// listener already delivered an update (a match made while the entity was
// created, before any event existed).
template<typename EntityData>
rmw_ret_t
ensure_event_guard(EntityData * data, int index)
{
  std::lock_guard<std::mutex> lock(data->event_state_mutex);
  EventState & state = data->event_states[index];
  if (state.guard != nullptr) {
    return RMW_RET_OK;
  }
  if (int2dds_guardcondition_new(&state.guard) != INT2DDS_RET_OK || state.guard == nullptr) {
    state.guard = nullptr;
    RMW_SET_ERROR_MSG("failed to create event guard condition");
    return RMW_RET_ERROR;
  }
  if (state.changed) {
    raise_event_guard(state);
  }
  return RMW_RET_OK;
}

}  // namespace

int
listener_event_index(rmw_event_type_t event_type)
{
  // A publisher and a subscription have disjoint event types, so the indices
  // can overlap between them.
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_LOST:
    case RMW_EVENT_LIVELINESS_CHANGED:
      return 0;
    case RMW_EVENT_OFFERED_DEADLINE_MISSED:
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED:
      return 1;
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE:
      return 2;
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_PUBLICATION_MATCHED:
    case RMW_EVENT_SUBSCRIPTION_MATCHED:
      return 3;
#endif
    case RMW_EVENT_MESSAGE_LOST:
      return 4;
    default:
      return -1;
  }
}

void
raise_event_guard(EventState & state)
{
  if (state.guard == nullptr) {
    return;
  }
  state.raised.store(true);
  (void)int2dds_guardcondition_set_trigger_value(state.guard, true);
  // The core guard calls back only the wait set that attached it last.
  guard_waiters_notify(state.guard);
}

void
lower_event_guard(EventState & state)
{
  if (state.guard != nullptr) {
    state.raised.store(false);
    (void)int2dds_guardcondition_set_trigger_value(state.guard, false);
  }
}

void
delete_event_guards(std::array<EventState, kListenerEventStates> & states)
{
  for (auto & state : states) {
    if (state.guard != nullptr) {
      int2dds_guardcondition_delete(state.guard);
      state.guard = nullptr;
    }
  }
}

void
set_callback_slot(
  std::mutex & mutex,
  CallbackSlot & slot,
  rmw_event_callback_t callback,
  const void * user_data,
  size_t backlog_limit)
{
  std::lock_guard<std::mutex> lock(mutex);
  slot.callback = callback;
  slot.user_data = user_data;
  if (callback != nullptr && slot.unread > 0) {
    size_t backlog = slot.unread;
    if (backlog_limit > 0 && backlog > backlog_limit) {
      backlog = backlog_limit;
    }
    callback(user_data, backlog);
    slot.unread = 0;
  }
}

void
build_publisher_listener(
  PublisherData * pub_data, Int2DdsDataWriterListener * listener_out, uint32_t * mask_out)
{
  fill_publisher_listener(pub_data, listener_out);
  std::lock_guard<std::mutex> lock(pub_data->listener_mask_mutex);
  *mask_out = INT2DDS_STATUS_PUBLICATION_MATCHED | pub_data->listener_event_mask;
}

void
build_subscription_listener(
  SubscriptionData * sub_data, Int2DdsDataReaderListener * listener_out, uint32_t * mask_out)
{
  fill_subscription_listener(sub_data, listener_out);
  std::lock_guard<std::mutex> lock(sub_data->listener_mask_mutex);
  *mask_out = INT2DDS_STATUS_DATA_AVAILABLE | INT2DDS_STATUS_SUBSCRIPTION_MATCHED |
    sub_data->listener_event_mask;
}

void
refresh_subscription_listener(SubscriptionData * sub_data)
{
  if (sub_data == nullptr || sub_data->datareader == nullptr) {
    return;
  }
  Int2DdsDataReaderListener listener{};
  fill_subscription_listener(sub_data, &listener);
  std::lock_guard<std::mutex> lock(sub_data->listener_mask_mutex);
  (void)int2dds_datareader_set_listener(
    sub_data->datareader, &listener,
    INT2DDS_STATUS_DATA_AVAILABLE | INT2DDS_STATUS_SUBSCRIPTION_MATCHED |
    sub_data->listener_event_mask);
}

rmw_ret_t
enable_publisher_event(PublisherData * pub_data, rmw_event_type_t event_type)
{
  const int index = listener_event_index(event_type);
  const uint32_t event_mask = listener_event_status_mask(event_type);
  if (pub_data == nullptr || pub_data->datawriter == nullptr || index < 0 || event_mask == 0) {
    RMW_SET_ERROR_MSG("publisher event cannot be enabled");
    return RMW_RET_ERROR;
  }
  rmw_ret_t ret = ensure_event_guard(pub_data, index);
  if (ret != RMW_RET_OK) {
    return ret;
  }

  bool newly_enabled = false;
  {
    std::lock_guard<std::mutex> lock(pub_data->listener_mask_mutex);
    if ((pub_data->listener_event_mask & event_mask) == 0) {
      Int2DdsDataWriterListener listener{};
      fill_publisher_listener(pub_data, &listener);
      const uint32_t mask =
        INT2DDS_STATUS_PUBLICATION_MATCHED | pub_data->listener_event_mask | event_mask;
      const Int2DdsRet set_ret =
        int2dds_datawriter_set_listener(pub_data->datawriter, &listener, mask);
      if (set_ret != INT2DDS_RET_OK) {
        RMW_SET_ERROR_MSG("failed to enable publisher event listener");
        return RMW_RET_ERROR;
      }
      pub_data->listener_event_mask |= event_mask;
      newly_enabled = true;
    }
  }

  // A status raised before its listener callback was enabled never reached the
  // listener, but stays in the writer's status changes until a get_*_status call
  // reads it. Any status raised after the callback was enabled goes through the
  // listener, so checking here, after set_listener, misses nothing.
  uint32_t status_changes = 0;
  if (newly_enabled &&
    int2dds_datawriter_get_status_changes(pub_data->datawriter, &status_changes) ==
    INT2DDS_RET_OK && (status_changes & event_mask) != 0)
  {
    std::lock_guard<std::mutex> lock(pub_data->event_state_mutex);
    raise_event_guard(pub_data->event_states[index]);
  }
  return RMW_RET_OK;
}

rmw_ret_t
enable_subscription_event(SubscriptionData * sub_data, rmw_event_type_t event_type)
{
  const int index = listener_event_index(event_type);
  const uint32_t event_mask = listener_event_status_mask(event_type);
  if (sub_data == nullptr || sub_data->datareader == nullptr || index < 0 || event_mask == 0) {
    RMW_SET_ERROR_MSG("subscription event cannot be enabled");
    return RMW_RET_ERROR;
  }
  rmw_ret_t ret = ensure_event_guard(sub_data, index);
  if (ret != RMW_RET_OK) {
    return ret;
  }

  bool newly_enabled = false;
  {
    std::lock_guard<std::mutex> lock(sub_data->listener_mask_mutex);
    if ((sub_data->listener_event_mask & event_mask) == 0) {
      Int2DdsDataReaderListener listener{};
      fill_subscription_listener(sub_data, &listener);
      const uint32_t mask = INT2DDS_STATUS_DATA_AVAILABLE | INT2DDS_STATUS_SUBSCRIPTION_MATCHED |
        sub_data->listener_event_mask | event_mask;
      const Int2DdsRet set_ret =
        int2dds_datareader_set_listener(sub_data->datareader, &listener, mask);
      if (set_ret != INT2DDS_RET_OK) {
        RMW_SET_ERROR_MSG("failed to enable subscription event listener");
        return RMW_RET_ERROR;
      }
      sub_data->listener_event_mask |= event_mask;
      newly_enabled = true;
    }
  }

  // See enable_publisher_event.
  uint32_t status_changes = 0;
  if (newly_enabled &&
    int2dds_datareader_get_status_changes(sub_data->datareader, &status_changes) ==
    INT2DDS_RET_OK && (status_changes & event_mask) != 0)
  {
    std::lock_guard<std::mutex> lock(sub_data->event_state_mutex);
    raise_event_guard(sub_data->event_states[index]);
  }
  return RMW_RET_OK;
}

void
refresh_service_listener(ServiceData * srv_data)
{
  if (srv_data == nullptr || srv_data->request_reader == nullptr) {
    return;
  }
  uint32_t mask = 0;
  {
    std::lock_guard<std::mutex> lock(srv_data->listener_mutex);
    if (srv_data->new_request_slot.callback != nullptr) {
      mask |= INT2DDS_STATUS_DATA_AVAILABLE;
    }
  }
  Int2DdsDataReaderListener listener{};
  listener.on_data_available = on_service_data_available;
  listener.user_context = srv_data;
  (void)int2dds_datareader_set_listener(srv_data->request_reader, &listener, mask);
}

void
refresh_client_listener(ClientData * cli_data)
{
  if (cli_data == nullptr || cli_data->response_reader == nullptr) {
    return;
  }
  uint32_t mask = 0;
  {
    std::lock_guard<std::mutex> lock(cli_data->listener_mutex);
    if (cli_data->new_response_slot.callback != nullptr) {
      mask |= INT2DDS_STATUS_DATA_AVAILABLE;
    }
  }
  Int2DdsDataReaderListener listener{};
  listener.on_data_available = on_client_data_available;
  listener.user_context = cli_data;
  (void)int2dds_datareader_set_listener(cli_data->response_reader, &listener, mask);
}

}  // namespace rmw_int2dds_cpp
