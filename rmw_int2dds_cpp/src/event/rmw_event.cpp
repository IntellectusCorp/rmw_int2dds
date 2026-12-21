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

#include <algorithm>
#include <mutex>
#include <new>

#include "rmw/rmw.h"
#include "rmw/event.h"
#include "rmw/error_handling.h"
#include "rmw/events_statuses/events_statuses.h"
#include "rmw/qos_policy_kind.h"

// ROS 2 Iron and newer (e.g. Jazzy) expose matched events; stock Humble does not
// define the RMW_EVENT_*_MATCHED enum values nor rmw/events_statuses/matched.h.
// Feature-detect so a single source builds on both distros: matched event cases
// compile only where the API actually exists.
#if __has_include("rmw/events_statuses/matched.h")
#define RMW_INT2DDS_HAS_MATCHED_EVENT 1
#include "rmw/events_statuses/matched.h"
#endif

#if __has_include("rmw/events_statuses/incompatible_type.h")
#define RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT 1
#include "rmw/events_statuses/incompatible_type.h"
#endif

#include "int2dds-ffi.h"  // NOLINT(build/include_subdir): vendored FFI header
#include "rmw_int2dds_cpp/identifier.hpp"
#include "rmw_int2dds_cpp/types.hpp"
#include "../common/listeners.hpp"  // NOLINT(build/include_subdir)
#include "../wait/waitset_registry.hpp"  // NOLINT(build/include)


namespace
{


[[maybe_unused]] bool
is_supported_publisher_event(rmw_event_type_t event_type)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_LOST:
    case RMW_EVENT_OFFERED_DEADLINE_MISSED:
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
#ifdef RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT
    case RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE:
#endif
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_PUBLICATION_MATCHED:
#endif
      return true;
    default:
      return false;
  }
}

[[maybe_unused]] bool
is_supported_subscription_event(rmw_event_type_t event_type)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_CHANGED:
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED:
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE:
#ifdef RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT
    case RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE:
#endif
    case RMW_EVENT_MESSAGE_LOST:
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_SUBSCRIPTION_MATCHED:
#endif
      return true;
    default:
      return false;
  }
}

[[maybe_unused]] bool
is_supported_event_type(rmw_event_type_t event_type)
{
  return is_supported_publisher_event(event_type) || is_supported_subscription_event(event_type);
}

[[maybe_unused]] uint32_t
event_type_to_status_mask(rmw_event_type_t event_type)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_LOST:
      return INT2DDS_STATUS_LIVELINESS_LOST;
    case RMW_EVENT_OFFERED_DEADLINE_MISSED:
      return INT2DDS_STATUS_OFFERED_DEADLINE_MISSED;
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
      return INT2DDS_STATUS_OFFERED_INCOMPATIBLE_QOS;
#ifdef RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT
    case RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE:
      return INT2DDS_STATUS_OFFERED_INCOMPATIBLE_TYPE;
#endif
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_PUBLICATION_MATCHED:
      return INT2DDS_STATUS_PUBLICATION_MATCHED;
#endif
    case RMW_EVENT_LIVELINESS_CHANGED:
      return INT2DDS_STATUS_LIVELINESS_CHANGED;
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED:
      return INT2DDS_STATUS_REQUESTED_DEADLINE_MISSED;
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE:
      return INT2DDS_STATUS_REQUESTED_INCOMPATIBLE_QOS;
#ifdef RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT
    case RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE:
      return INT2DDS_STATUS_REQUESTED_INCOMPATIBLE_TYPE;
#endif
    case RMW_EVENT_MESSAGE_LOST:
      return INT2DDS_STATUS_SAMPLE_LOST;
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_SUBSCRIPTION_MATCHED:
      return INT2DDS_STATUS_SUBSCRIPTION_MATCHED;
#endif
    default:
      return 0;
  }
}

[[maybe_unused]] Int2DdsStatusCondition *
ensure_publisher_status_condition(rmw_int2dds_cpp::PublisherData * pub_data)
{
  if (pub_data == nullptr || pub_data->datawriter == nullptr) {
    return nullptr;
  }

  if (pub_data->status_condition != nullptr) {
    return pub_data->status_condition;
  }

  Int2DdsStatusCondition * status_condition = nullptr;
  Int2DdsRet ret = int2dds_datawriter_get_statuscondition(pub_data->datawriter, &status_condition);
  if (ret != INT2DDS_RET_OK) {
    return nullptr;
  }
  ret = int2dds_statuscondition_set_enabled_statuses(status_condition, 0u);
  if (ret != INT2DDS_RET_OK) {
    return nullptr;
  }

  pub_data->status_condition = status_condition;
  return pub_data->status_condition;
}

[[maybe_unused]] Int2DdsStatusCondition *
ensure_subscription_status_condition(rmw_int2dds_cpp::SubscriptionData * sub_data)
{
  if (sub_data == nullptr || sub_data->datareader == nullptr) {
    return nullptr;
  }

  if (sub_data->status_condition != nullptr) {
    return sub_data->status_condition;
  }

  Int2DdsStatusCondition * status_condition = nullptr;
  Int2DdsRet ret = int2dds_datareader_get_statuscondition(sub_data->datareader, &status_condition);
  if (ret != INT2DDS_RET_OK) {
    return nullptr;
  }
  ret = int2dds_statuscondition_set_enabled_statuses(status_condition, 0u);
  if (ret != INT2DDS_RET_OK) {
    return nullptr;
  }

  sub_data->status_condition = status_condition;
  return sub_data->status_condition;
}

[[maybe_unused]] rmw_ret_t
configure_status_condition(
  Int2DdsStatusCondition * status_condition,
  rmw_event_type_t event_type)
{
  if (status_condition == nullptr) {
    RMW_SET_ERROR_MSG("status condition is null");
    return RMW_RET_ERROR;
  }

  uint32_t status_mask = event_type_to_status_mask(event_type);
  if (status_mask == 0) {
    return RMW_RET_UNSUPPORTED;
  }

  uint32_t enabled_mask = 0;
  Int2DdsRet ret = int2dds_statuscondition_get_enabled_statuses(status_condition, &enabled_mask);
  if (ret != INT2DDS_RET_OK) {
    RMW_SET_ERROR_MSG("failed to read status condition mask");
    return RMW_RET_ERROR;
  }

  ret = int2dds_statuscondition_set_enabled_statuses(
    status_condition, enabled_mask | status_mask);
  if (ret != INT2DDS_RET_OK) {
    RMW_SET_ERROR_MSG("failed to configure status condition");
    return RMW_RET_ERROR;
  }

  return RMW_RET_OK;
}

[[maybe_unused]] rmw_int2dds_cpp::EventData *
allocate_event_data()
{
  return new (std::nothrow) rmw_int2dds_cpp::EventData();
}

rmw_qos_policy_kind_t
int2dds_qos_policy_to_rmw(Int2DdsQosPolicyId policy_id)
{
  switch (policy_id) {
    case Durability:
      return RMW_QOS_POLICY_DURABILITY;
    case Deadline:
      return RMW_QOS_POLICY_DEADLINE;
    case Liveliness:
      return RMW_QOS_POLICY_LIVELINESS;
    case Reliability:
      return RMW_QOS_POLICY_RELIABILITY;
    case History:
      return RMW_QOS_POLICY_HISTORY;
    case Lifespan:
      return RMW_QOS_POLICY_LIFESPAN;
    default:
      return RMW_QOS_POLICY_INVALID;
  }
}


// Counts of a status read from the core, in EventState form.
struct CoreCounts
{
  int32_t total_count{0};
  int32_t total_count_change{0};
  int32_t current_count{0};
  int32_t current_count_change{0};
  int32_t last_policy_id{0};
};

bool
read_publisher_core_status(
  rmw_int2dds_cpp::PublisherData * pub_data, rmw_event_type_t event_type, CoreCounts * out)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_LOST: {
        Int2DdsLivelinessLostStatus s{};
        if (int2dds_datawriter_get_liveliness_lost_status(pub_data->datawriter, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        return true;
      }
    case RMW_EVENT_OFFERED_DEADLINE_MISSED: {
        Int2DdsOfferedDeadlineMissedStatus s{};
        if (int2dds_datawriter_get_offered_deadline_missed_status(pub_data->datawriter, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        return true;
      }
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE: {
        Int2DdsOfferedIncompatibleQosStatus s{};
        if (int2dds_datawriter_get_offered_incompatible_qos_status(pub_data->datawriter, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        out->last_policy_id = static_cast<int32_t>(s.last_policy_id);
        return true;
      }
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_PUBLICATION_MATCHED: {
        Int2DdsPublicationMatchedStatus s{};
        if (int2dds_datawriter_get_publication_matched_status(pub_data->datawriter, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        out->current_count = s.current_count;
        out->current_count_change = s.current_count_change;
        return true;
      }
#endif
    default:
      return false;
  }
}

bool
read_subscription_core_status(
  rmw_int2dds_cpp::SubscriptionData * sub_data, rmw_event_type_t event_type, CoreCounts * out)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_CHANGED: {
        Int2DdsLivelinessChangedStatus s{};
        if (int2dds_datareader_get_liveliness_changed_status(sub_data->datareader, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.alive_count;
        out->current_count = s.not_alive_count;
        out->total_count_change = s.alive_count_change;
        out->current_count_change = s.not_alive_count_change;
        return true;
      }
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED: {
        Int2DdsRequestedDeadlineMissedStatus s{};
        if (int2dds_datareader_get_requested_deadline_missed_status(sub_data->datareader, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        return true;
      }
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE: {
        Int2DdsRequestedIncompatibleQosStatus s{};
        if (int2dds_datareader_get_requested_incompatible_qos_status(sub_data->datareader, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        out->last_policy_id = static_cast<int32_t>(s.last_policy_id);
        return true;
      }
    case RMW_EVENT_MESSAGE_LOST: {
        Int2DdsSampleLostStatus s{};
        if (int2dds_datareader_get_sample_lost_status(sub_data->datareader, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        return true;
      }
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    case RMW_EVENT_SUBSCRIPTION_MATCHED: {
        Int2DdsSubscriptionMatchedStatus s{};
        if (int2dds_datareader_get_subscription_matched_status(sub_data->datareader, &s) !=
          INT2DDS_RET_OK)
        {
          return false;
        }
        out->total_count = s.total_count;
        out->total_count_change = s.total_count_change;
        out->current_count = s.current_count;
        out->current_count_change = s.current_count_change;
        return true;
      }
#endif
    default:
      return false;
  }
}

bool
read_core_status(
  const rmw_int2dds_cpp::EventData * event_data, CoreCounts * out)
{
  if (event_data->is_publisher) {
    auto * pub_data = static_cast<rmw_int2dds_cpp::PublisherData *>(event_data->entity_data);
    return pub_data->datawriter != nullptr &&
           read_publisher_core_status(pub_data, event_data->event_type, out);
  }
  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(event_data->entity_data);
  return sub_data->datareader != nullptr &&
         read_subscription_core_status(sub_data, event_data->event_type, out);
}

bool
is_matched_event(rmw_event_type_t event_type)
{
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
  return event_type == RMW_EVENT_PUBLICATION_MATCHED ||
         event_type == RMW_EVENT_SUBSCRIPTION_MATCHED;
#else
  (void)event_type;
  return false;
#endif
}

void
adopt_core_counts(rmw_int2dds_cpp::EventState & state, const CoreCounts & counts)
{
  state.total_count = counts.total_count;
  state.total_count_change = counts.total_count_change;
  state.current_count = counts.current_count;
  state.current_count_change = counts.current_count_change;
  state.last_policy_id = counts.last_policy_id;
}

// Copy an event state into the rmw status struct of its type.
void
report_event_state(
  rmw_event_type_t event_type, const rmw_int2dds_cpp::EventState & state, void * event_info)
{
  switch (event_type) {
    case RMW_EVENT_LIVELINESS_LOST: {
        auto * status = static_cast<rmw_liveliness_lost_status_t *>(event_info);
        status->total_count = state.total_count;
        status->total_count_change = state.total_count_change;
        break;
      }
    case RMW_EVENT_OFFERED_DEADLINE_MISSED: {
        auto * status = static_cast<rmw_offered_deadline_missed_status_t *>(event_info);
        status->total_count = state.total_count;
        status->total_count_change = state.total_count_change;
        break;
      }
    case RMW_EVENT_REQUESTED_DEADLINE_MISSED: {
        auto * status = static_cast<rmw_requested_deadline_missed_status_t *>(event_info);
        status->total_count = state.total_count;
        status->total_count_change = state.total_count_change;
        break;
      }
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE: {
        // Both rmw status types are rmw_qos_incompatible_event_status_t.
        auto * status = static_cast<rmw_qos_incompatible_event_status_t *>(event_info);
        status->total_count = state.total_count;
        status->total_count_change = state.total_count_change;
        status->last_policy_kind =
          int2dds_qos_policy_to_rmw(static_cast<Int2DdsQosPolicyId>(state.last_policy_id));
        break;
      }
    case RMW_EVENT_MESSAGE_LOST: {
        auto * status = static_cast<rmw_message_lost_status_t *>(event_info);
        status->total_count = state.total_count > 0 ? static_cast<size_t>(state.total_count) : 0u;
        status->total_count_change =
          state.total_count_change > 0 ? static_cast<size_t>(state.total_count_change) : 0u;
        break;
      }
    case RMW_EVENT_LIVELINESS_CHANGED: {
        auto * status = static_cast<rmw_liveliness_changed_status_t *>(event_info);
        status->alive_count = state.total_count;
        status->not_alive_count = state.current_count;
        status->alive_count_change = state.total_count_change;
        status->not_alive_count_change = state.current_count_change;
        break;
      }
    default:
      break;
  }
}

template<typename EntityData>
rmw_ret_t
take_listener_event(
  const rmw_int2dds_cpp::EventData * event_data, EntityData * data, void * event_info)
{
  const rmw_event_type_t event_type = event_data->event_type;
  rmw_int2dds_cpp::EventState & state =
    data->event_states[rmw_int2dds_cpp::listener_event_index(event_type)];

  // The core can call the listener, which takes event_state_mutex, while holding
  // the entity's locks, and get_*_status takes those locks. So the lock is
  // released around every core status read; a value a listener delivered in that
  // window is kept.
  std::unique_lock<std::mutex> lock(data->event_state_mutex);

  if (is_matched_event(event_type)) {
#ifdef RMW_INT2DDS_HAS_MATCHED_EVENT
    lock.unlock();
    CoreCounts current;
    const bool read_ok = read_core_status(event_data, &current);
    lock.lock();
    if (!read_ok) {
      RMW_SET_ERROR_MSG("failed to get matched status");
      return RMW_RET_ERROR;
    }
    // The matched listener is always enabled and the core clears the status
    // change after calling it, so the change is what the listener accumulated.
    auto * status = static_cast<rmw_matched_status_t *>(event_info);
    int32_t total_count_change = current.total_count_change;
    int32_t current_count_change = current.current_count_change;
    if (state.changed) {
      total_count_change += state.total_count_change;
      current_count_change += state.current_count_change;
      state.changed = false;
    }
    status->total_count = current.total_count > 0 ? static_cast<size_t>(current.total_count) : 0u;
    status->total_count_change =
      total_count_change > 0 ? static_cast<size_t>(total_count_change) : 0u;
    status->current_count =
      current.current_count > 0 ? static_cast<size_t>(current.current_count) : 0u;
    status->current_count_change = current_count_change;
    state.total_count_change = 0;
    state.current_count_change = 0;
#endif
  } else {
    if (state.changed) {
      state.changed = false;
    } else {
      // No listener update since the last take: report the core status, which
      // holds a status raised before the listener callback was enabled.
      lock.unlock();
      CoreCounts current;
      const bool read_ok = read_core_status(event_data, &current);
      lock.lock();
      if (!read_ok) {
        RMW_SET_ERROR_MSG("failed to get event status");
        return RMW_RET_ERROR;
      }
      if (!state.changed) {
        adopt_core_counts(state, current);
      }
      state.changed = false;
    }
    report_event_state(event_type, state, event_info);
    state.total_count_change = 0;
    state.current_count_change = 0;
  }

  rmw_int2dds_cpp::lower_event_guard(state);
  return RMW_RET_OK;
}

// The incompatible type events have no int2dds listener callback, so they are
// read straight from the core status.
rmw_ret_t
take_incompatible_type_event(const rmw_int2dds_cpp::EventData * event_data, void * event_info)
{
#ifdef RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT
  auto * status = static_cast<rmw_incompatible_type_status_t *>(event_info);
  if (event_data->is_publisher) {
    auto * pub_data = static_cast<rmw_int2dds_cpp::PublisherData *>(event_data->entity_data);
    Int2DdsOfferedIncompatibleTypeStatus s{};
    if (pub_data->datawriter == nullptr ||
      int2dds_datawriter_get_offered_incompatible_type_status(pub_data->datawriter, &s) !=
      INT2DDS_RET_OK)
    {
      RMW_SET_ERROR_MSG("failed to get offered incompatible type status");
      return RMW_RET_ERROR;
    }
    status->total_count = s.total_count;
    status->total_count_change = s.total_count_change;
    return RMW_RET_OK;
  }
  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(event_data->entity_data);
  Int2DdsRequestedIncompatibleTypeStatus s{};
  if (sub_data->datareader == nullptr ||
    int2dds_datareader_get_requested_incompatible_type_status(sub_data->datareader, &s) !=
    INT2DDS_RET_OK)
  {
    RMW_SET_ERROR_MSG("failed to get requested incompatible type status");
    return RMW_RET_ERROR;
  }
  status->total_count = s.total_count;
  status->total_count_change = s.total_count_change;
  return RMW_RET_OK;
#else
  (void)event_data;
  (void)event_info;
  RMW_SET_ERROR_MSG("incompatible type events are not supported");
  return RMW_RET_UNSUPPORTED;
#endif
}

// rmw_event_set_callback for an event the listener reports: hand the changes
// accumulated so far to the new callback, then let the listener call it for
// every later occurrence. The listener callback itself stays enabled either
// way, because the event guard rmw_wait waits on is raised by it.
template<typename EntityData>
void
set_listener_event_callback(
  const rmw_int2dds_cpp::EventData * event_data, EntityData * data,
  rmw_event_callback_t callback, const void * user_data)
{
  const rmw_event_type_t event_type = event_data->event_type;
  rmw_int2dds_cpp::EventState & state =
    data->event_states[rmw_int2dds_cpp::listener_event_index(event_type)];
  std::unique_lock<std::mutex> lock(data->event_state_mutex);

  if (callback == nullptr) {
    state.callback = nullptr;
    state.user_data = nullptr;
    return;
  }

  if (is_matched_event(event_type)) {
    if (state.total_count_change > 0) {
      callback(user_data, static_cast<size_t>(state.total_count_change));
      lock.unlock();
      CoreCounts current;
      const bool read_ok = read_core_status(event_data, &current);
      lock.lock();
      if (read_ok) {
        state.total_count = current.total_count;
        state.current_count = current.current_count;
      }
      state.total_count_change = 0;
      state.current_count_change = 0;
    }
  } else {
    lock.unlock();
    CoreCounts current;
    const bool read_ok = read_core_status(event_data, &current);
    lock.lock();
    if (read_ok && !state.changed) {
      adopt_core_counts(state, current);
    }
    // LIVELINESS_CHANGED reports alive and not-alive changes together.
    const int32_t pending = event_type == RMW_EVENT_LIVELINESS_CHANGED ?
      state.total_count_change + state.current_count_change : state.total_count_change;
    if (pending > 0) {
      callback(user_data, static_cast<size_t>(pending));
      state.total_count_change = 0;
      state.current_count_change = 0;
    }
  }

  state.callback = callback;
  state.user_data = user_data;
}

bool
is_incompatible_type_event(rmw_event_type_t event_type)
{
#ifdef RMW_INT2DDS_HAS_INCOMPATIBLE_TYPE_EVENT
  return event_type == RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE ||
         event_type == RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE;
#else
  (void)event_type;
  return false;
#endif
}

}  // namespace

// Central EventData deleter, shared by rmw_event_fini and the entity
// destroy paths, so every EventData is freed through one place.
namespace rmw_int2dds_cpp
{
void free_event_data(EventData * event_data)
{
  if (event_data == nullptr) {
    return;
  }
  delete event_data;
}
}  // namespace rmw_int2dds_cpp

extern "C"
{
rmw_ret_t
rmw_publisher_event_init(
  rmw_event_t * rmw_event,
  const rmw_publisher_t * publisher,
  rmw_event_type_t event_type)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(rmw_event, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher, RMW_RET_INVALID_ARGUMENT);

  if (publisher->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("publisher not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  if (rmw_event->implementation_identifier != nullptr || rmw_event->data != nullptr) {
    RMW_SET_ERROR_MSG("event already initialized");
    return RMW_RET_INVALID_ARGUMENT;
  }

  if (!is_supported_publisher_event(event_type)) {
    return RMW_RET_UNSUPPORTED;
  }

  auto * pub_data = static_cast<rmw_int2dds_cpp::PublisherData *>(publisher->data);
  if (pub_data == nullptr) {
    RMW_SET_ERROR_MSG("publisher data is null");
    return RMW_RET_ERROR;
  }

  rmw_ret_t ret = RMW_RET_OK;
  if (is_incompatible_type_event(event_type)) {
    // No listener callback reports this status: wait on the writer's
    // StatusCondition for it.
    Int2DdsStatusCondition * status_condition = ensure_publisher_status_condition(pub_data);
    if (status_condition == nullptr) {
      RMW_SET_ERROR_MSG("failed to get publisher status condition");
      return RMW_RET_ERROR;
    }
    ret = configure_status_condition(status_condition, event_type);
  } else {
    // Events are waited on through their event guard. The writer's
    // StatusCondition is left alone.
    ret = rmw_int2dds_cpp::enable_publisher_event(pub_data, event_type);
  }
  if (ret != RMW_RET_OK) {
    return ret;
  }

  auto * event_data = allocate_event_data();
  if (event_data == nullptr) {
    RMW_SET_ERROR_MSG("failed to allocate event data");
    return RMW_RET_BAD_ALLOC;
  }

  event_data->event_type = event_type;
  event_data->entity_data = pub_data;
  event_data->is_publisher = true;

  // Hand ownership to the publisher so the EventData is freed on
  // rmw_destroy_publisher even when rcl never calls rmw_event_fini.
  {
    std::lock_guard<std::mutex> guard(pub_data->event_mutex);
    pub_data->events.push_back(event_data);
  }

  rmw_event->implementation_identifier = rmw_int2dds_cpp::implementation_identifier;
  rmw_event->data = event_data;
  rmw_event->event_type = event_type;

  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_event_init(
  rmw_event_t * rmw_event,
  const rmw_subscription_t * subscription,
  rmw_event_type_t event_type)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(rmw_event, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("subscription not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  if (rmw_event->implementation_identifier != nullptr || rmw_event->data != nullptr) {
    RMW_SET_ERROR_MSG("event already initialized");
    return RMW_RET_INVALID_ARGUMENT;
  }

  if (!is_supported_subscription_event(event_type)) {
    return RMW_RET_UNSUPPORTED;
  }

  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);
  if (sub_data == nullptr) {
    RMW_SET_ERROR_MSG("subscription data is null");
    return RMW_RET_ERROR;
  }

  rmw_ret_t ret = RMW_RET_OK;
  if (is_incompatible_type_event(event_type)) {
    // See rmw_publisher_event_init.
    Int2DdsStatusCondition * status_condition = ensure_subscription_status_condition(sub_data);
    if (status_condition == nullptr) {
      RMW_SET_ERROR_MSG("failed to get subscription status condition");
      return RMW_RET_ERROR;
    }
    ret = configure_status_condition(status_condition, event_type);
  } else {
    // See rmw_publisher_event_init. The reader's StatusCondition keeps
    // DATA_AVAILABLE only, for the subscription's data wait.
    ret = rmw_int2dds_cpp::enable_subscription_event(sub_data, event_type);
  }
  if (ret != RMW_RET_OK) {
    return ret;
  }

  auto * event_data = allocate_event_data();
  if (event_data == nullptr) {
    RMW_SET_ERROR_MSG("failed to allocate event data");
    return RMW_RET_BAD_ALLOC;
  }

  event_data->event_type = event_type;
  event_data->entity_data = sub_data;
  event_data->is_publisher = false;

  // Hand ownership to the subscription so the EventData is freed on
  // rmw_destroy_subscription even when rcl never calls rmw_event_fini.
  {
    std::lock_guard<std::mutex> guard(sub_data->event_mutex);
    sub_data->events.push_back(event_data);
  }

  rmw_event->implementation_identifier = rmw_int2dds_cpp::implementation_identifier;
  rmw_event->data = event_data;
  rmw_event->event_type = event_type;

  return RMW_RET_OK;
}

rmw_ret_t
rmw_take_event(
  const rmw_event_t * event_handle,
  void * event_info,
  bool * taken)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(event_handle, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(event_info, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(taken, RMW_RET_INVALID_ARGUMENT);

  if (event_handle->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("event handle not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * event_data = static_cast<rmw_int2dds_cpp::EventData *>(event_handle->data);
  if (event_data == nullptr) {
    RMW_SET_ERROR_MSG("event data is null");
    return RMW_RET_ERROR;
  }

  if (!is_supported_event_type(event_data->event_type)) {
    return RMW_RET_UNSUPPORTED;
  }

  // rmw events are level-triggered status reads: rmw_take_event always
  // reports taken=true with the current status snapshot (even when nothing
  // changed since the last take), which rclcpp::EventHandler::execute and
  // rcl_take_event rely on.
  if (event_data->entity_data == nullptr) {
    RMW_SET_ERROR_MSG("event entity data is null");
    return RMW_RET_ERROR;
  }

  rmw_ret_t rmw_ret = RMW_RET_OK;
  if (is_incompatible_type_event(event_data->event_type)) {
    rmw_ret = take_incompatible_type_event(event_data, event_info);
  } else if (event_data->is_publisher) {
    rmw_ret = take_listener_event(
      event_data, static_cast<rmw_int2dds_cpp::PublisherData *>(event_data->entity_data),
      event_info);
  } else {
    rmw_ret = take_listener_event(
      event_data, static_cast<rmw_int2dds_cpp::SubscriptionData *>(event_data->entity_data),
      event_info);
  }
  if (rmw_ret != RMW_RET_OK) {
    return rmw_ret;
  }

  *taken = true;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_event_fini(rmw_event_t * event)
{
  if (event != nullptr && event->data != nullptr) {
    auto * event_data = static_cast<rmw_int2dds_cpp::EventData *>(event->data);
    // Detach from the owning entity's tracking list first, so a later
    // entity destroy will not double-free this EventData. (rcl currently never
    // calls this path - measured fini count 0 - but stay robust if it does.)
    if (event_data->entity_data != nullptr) {
      if (event_data->is_publisher) {
        auto * pd = static_cast<rmw_int2dds_cpp::PublisherData *>(event_data->entity_data);
        std::lock_guard<std::mutex> guard(pd->event_mutex);
        auto & v = pd->events;
        v.erase(std::remove(v.begin(), v.end(), event_data), v.end());
      } else {
        auto * sd = static_cast<rmw_int2dds_cpp::SubscriptionData *>(event_data->entity_data);
        std::lock_guard<std::mutex> guard(sd->event_mutex);
        auto & v = sd->events;
        v.erase(std::remove(v.begin(), v.end(), event_data), v.end());
      }
    }
    // The EventData pointer is a wait set cache key (cached_events).
    rmw_int2dds_cpp::waitset_registry_clean_caches();
    rmw_int2dds_cpp::free_event_data(event_data);
    event->data = nullptr;
  }
  return RMW_RET_OK;
}

rmw_ret_t
rmw_event_set_callback(
  rmw_event_t * event,
  rmw_event_callback_t callback,
  const void * user_data)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(event, RMW_RET_INVALID_ARGUMENT);

  if (event->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("event not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * event_data = static_cast<rmw_int2dds_cpp::EventData *>(event->data);
  if (event_data == nullptr) {
    RMW_SET_ERROR_MSG("event data is null");
    return RMW_RET_ERROR;
  }
  if (event_data->entity_data == nullptr) {
    return RMW_RET_OK;
  }

  if (is_incompatible_type_event(event_data->event_type)) {
    // No listener reports this status, so a callback only hears of what the
    // core counted before it was registered.
    if (callback != nullptr) {
      if (event_data->is_publisher) {
        auto * pub_data = static_cast<rmw_int2dds_cpp::PublisherData *>(event_data->entity_data);
        Int2DdsOfferedIncompatibleTypeStatus seed{};
        if (pub_data->datawriter != nullptr &&
          int2dds_datawriter_get_offered_incompatible_type_status(
            pub_data->datawriter, &seed) == INT2DDS_RET_OK && seed.total_count > 0)
        {
          callback(user_data, static_cast<size_t>(seed.total_count));
        }
      } else {
        auto * sub_data =
          static_cast<rmw_int2dds_cpp::SubscriptionData *>(event_data->entity_data);
        Int2DdsRequestedIncompatibleTypeStatus seed{};
        if (sub_data->datareader != nullptr &&
          int2dds_datareader_get_requested_incompatible_type_status(
            sub_data->datareader, &seed) == INT2DDS_RET_OK && seed.total_count > 0)
        {
          callback(user_data, static_cast<size_t>(seed.total_count));
        }
      }
    }
    return RMW_RET_OK;
  }

  if (event_data->is_publisher) {
    set_listener_event_callback(
      event_data, static_cast<rmw_int2dds_cpp::PublisherData *>(event_data->entity_data),
      callback, user_data);
  } else {
    set_listener_event_callback(
      event_data, static_cast<rmw_int2dds_cpp::SubscriptionData *>(event_data->entity_data),
      callback, user_data);
  }
  return RMW_RET_OK;
}

bool
rmw_event_type_is_supported(rmw_event_type_t rmw_event_type)
{
  return is_supported_event_type(rmw_event_type);
}
}  // extern "C"
