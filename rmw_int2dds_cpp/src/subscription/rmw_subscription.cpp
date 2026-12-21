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

#include <cinttypes>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <sstream>

#include "rmw/rmw.h"
#include "rmw/allocators.h"
#include "rmw/error_handling.h"
#include "rmw/get_network_flow_endpoints.h"
#include "rmw/subscription_content_filter_options.h"
#include "rmw/validate_full_topic_name.h"

#include "rcutils/allocator.h"
#include "rcutils/logging_macros.h"
#include "rcutils/strdup.h"

#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

#include "rmw/get_topic_endpoint_info.h"
#include "rmw_dds_common/qos.hpp"

#include "int2dds-ffi.h"  // NOLINT(build/include_subdir): vendored FFI header
#include "rmw_int2dds_cpp/identifier.hpp"
#include "rmw_int2dds_cpp/types.hpp"
#include "../wait/waitset_registry.hpp"  // NOLINT(build/include)
#include "../common/listeners.hpp"  // NOLINT(build/include_subdir)
#include "../common/type_hash_qos.hpp"
#include "../graph/graph_guard.hpp"
#include "../graph/discovery.hpp"

// Forward declarations from common utilities
namespace rmw_int2dds_cpp
{
rmw_gid_t generate_subscription_gid();
std::string ros_topic_to_dds_topic(const std::string & ros_topic);
std::string ros_topic_to_dds_topic(
  const char * ros_topic_name,
  bool avoid_ros_namespace_conventions);
std::string get_type_name(const rosidl_message_type_support_t * type_support);
std::string get_dds_type_name(const rosidl_message_type_support_t * type_support);
}

namespace
{

bool
is_unspecified_duration(const rmw_time_t & duration)
{
  const rmw_time_t unspecified = RMW_DURATION_UNSPECIFIED;
  return duration.sec == unspecified.sec && duration.nsec == unspecified.nsec;
}

bool
is_best_available_deadline(const rmw_time_t & duration)
{
#ifdef RMW_QOS_DEADLINE_BEST_AVAILABLE
  const rmw_time_t best_available = RMW_QOS_DEADLINE_BEST_AVAILABLE;
  return duration.sec == best_available.sec && duration.nsec == best_available.nsec;
#else
  (void)duration;
  return false;
#endif
}

bool
is_explicit_liveliness_policy(rmw_qos_liveliness_policy_t liveliness)
{
  if (liveliness == RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT ||
    liveliness == RMW_QOS_POLICY_LIVELINESS_UNKNOWN)
  {
    return false;
  }
// best-available marker; the *_LIVELINESS_* form is an enum, so #ifdef on it is always false
#ifdef RMW_QOS_DEADLINE_BEST_AVAILABLE
  if (liveliness == RMW_QOS_POLICY_LIVELINESS_BEST_AVAILABLE) {
    return false;
  }
#endif
  return true;
}

int32_t
liveliness_to_int2dds(rmw_qos_liveliness_policy_t liveliness)
{
  switch (liveliness) {
// The deprecated MANUAL_BY_NODE liveliness policy is gone from Lyrical's rmw.
// Enumerators are invisible to __has_include, so probe a header instead:
// rmw/get_service_endpoint_info.h, added in rmw 7.9.1 (ros2/rmw#371). That is
// NOT the same release the enumerator went in - it is still present at 7.8.2
// and gone by 7.10.1 - but no released distro ships an rmw in between, so the
// probe is exact everywhere this package builds:
//   jazzy 7.3.3, kilted 7.8.2  -> header absent,  enumerator present
//   lyrical 7.10.1             -> header present, enumerator absent
// Revisit if this ever has to build against rmw 7.9.x.
#if !__has_include("rmw/get_service_endpoint_info.h")
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    case RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_NODE:
#pragma GCC diagnostic pop
      return INT2DDS_QOS_LIVELINESS_MANUAL_BY_PARTICIPANT;
#endif
    case RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC:
      return INT2DDS_QOS_LIVELINESS_MANUAL_BY_TOPIC;
    case RMW_QOS_POLICY_LIVELINESS_AUTOMATIC:
    default:
      return INT2DDS_QOS_LIVELINESS_AUTOMATIC;
  }
}

int64_t
duration_to_ns(const rmw_time_t & duration)
{
  return static_cast<int64_t>(duration.sec) * 1000000000LL + static_cast<int64_t>(duration.nsec);
}

bool
diag_rmw_qos_enabled()
{
  return std::getenv("INT2DDS_DIAG_RMW_QOS") != nullptr;
}

bool
has_unknown_qos_policy(const rmw_qos_profile_t & qos)
{
  return qos.history == RMW_QOS_POLICY_HISTORY_UNKNOWN ||
         qos.reliability == RMW_QOS_POLICY_RELIABILITY_UNKNOWN ||
         qos.durability == RMW_QOS_POLICY_DURABILITY_UNKNOWN ||
         qos.liveliness == RMW_QOS_POLICY_LIVELINESS_UNKNOWN;
}

rmw_qos_profile_t
resolve_system_default_qos(rmw_qos_profile_t qos)
{
  if (qos.history == RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT) {
    qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  }
  if (qos.depth == 0 && qos.history == RMW_QOS_POLICY_HISTORY_KEEP_LAST) {
    qos.depth = rmw_qos_profile_default.depth;
  }
  if (qos.reliability == RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT) {
    qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
  }
  if (qos.durability == RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT) {
    qos.durability = RMW_QOS_POLICY_DURABILITY_VOLATILE;
  }
  if (qos.liveliness == RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT) {
    qos.liveliness = RMW_QOS_POLICY_LIVELINESS_AUTOMATIC;
  }
  return qos;
}

bool
content_filter_enabled(const rmw_subscription_content_filter_options_t * options)
{
  return options != nullptr &&
         options->filter_expression != nullptr &&
         options->filter_expression[0] != '\0';
}

struct TopicFieldDescriptors
{
  std::vector<std::string> names;
  std::vector<const char *> name_ptrs;
  std::vector<uint32_t> types;
  std::vector<uint8_t> is_key;
  bool has_key{false};
};

// Maps a ROS introspection type id to the int2dds field-type enum
// (INT2DDS_FIELD_*). Defined further below; forward-declared here so the
// content-filter field-descriptor builder can reuse the single source of truth
// instead of its own (incorrect) ad-hoc table.
int32_t ros_type_to_int2dds_field(uint8_t ros_type);

bool
append_field_descriptor(
  const char * name,
  uint8_t ros_type,
  bool is_array,
  bool is_upper_bound,
  bool is_key,
  TopicFieldDescriptors & descriptors)
{
  if (name == nullptr || is_array || is_upper_bound || ros_type == 0) {
    return false;
  }

  // int2dds_create_topic_with_field_descriptors takes its own scalar-only field
  // codes, NOT the INT2DDS_FIELD_* constants used everywhere else. The core says
  // so itself in ffi/src/topic.rs (field_descriptor_type): "a distinct encoding
  // from the INT2DDS_FIELD_* constants", mapping 0..9 to String, Int32, UInt32,
  // Int16, UInt16, Int64, UInt64, Int8, UInt8, Bool and rejecting everything
  // else. Feeding it INT2DDS_FIELD_* registers every field under the wrong type
  // and content filtering silently stops matching, so keep this table in step
  // with that function rather than with ros_type_to_int2dds_field().
  //
  // Types outside the table (float, double, char, wchar, nested, sequences) have
  // no code, so return false and let the caller fall back to an unfiltered
  // subscription instead of registering a wrong one.
  uint32_t field_type = 0;
  switch (ros_type) {
    case rosidl_typesupport_introspection_c__ROS_TYPE_STRING:
      field_type = 0;
      break;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT32:
      field_type = 1;
      break;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT32:
      field_type = 2;
      break;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT16:
      field_type = 3;
      break;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT16:
      field_type = 4;
      break;
    // int64/uint64 have codes (5 and 6) but filtering on them does not work:
    // the core aligns to the absolute buffer offset instead of the offset within
    // the payload, so an 8-byte field is read 4 bytes past its real position
    // (ffi/src/data.rs, cdr_parse_field_value). Narrower fields are unaffected
    // because offset 4 already satisfies their alignment. Registering them
    // anyway would set is_cft_enabled and then deliver everything, which is
    // worse than reporting no filter: callers can filter themselves once they
    // know the middleware will not. Restore these two once the core is fixed.
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT64:
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT64:
      return false;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT8:
      field_type = 7;
      break;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT8:
      field_type = 8;
      break;
    case rosidl_typesupport_introspection_c__ROS_TYPE_BOOL:
      field_type = 9;
      break;
    default:
      return false;
  }
  descriptors.names.emplace_back(name);
  descriptors.types.push_back(field_type);
  descriptors.is_key.push_back(is_key ? 1U : 0U);
  descriptors.has_key = descriptors.has_key || is_key;
  return true;
}

int32_t
ros_type_to_int2dds_field(uint8_t ros_type)
{
  switch (ros_type) {
    case rosidl_typesupport_introspection_c__ROS_TYPE_BOOL:
      return INT2DDS_FIELD_BOOL;
    case rosidl_typesupport_introspection_c__ROS_TYPE_BYTE:
      return INT2DDS_FIELD_BYTE;
    case rosidl_typesupport_introspection_c__ROS_TYPE_CHAR:
      return INT2DDS_FIELD_CHAR8;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT8:
      return INT2DDS_FIELD_INT8;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT16:
      return INT2DDS_FIELD_INT16;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT32:
      return INT2DDS_FIELD_INT32;
    case rosidl_typesupport_introspection_c__ROS_TYPE_INT64:
      return INT2DDS_FIELD_INT64;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT8:
      return INT2DDS_FIELD_UINT8;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT16:
      return INT2DDS_FIELD_UINT16;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT32:
      return INT2DDS_FIELD_UINT32;
    case rosidl_typesupport_introspection_c__ROS_TYPE_UINT64:
      return INT2DDS_FIELD_UINT64;
    case rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT:
      return INT2DDS_FIELD_FLOAT32;
    case rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE:
      return INT2DDS_FIELD_FLOAT64;
    case rosidl_typesupport_introspection_c__ROS_TYPE_STRING:
      return INT2DDS_FIELD_STRING;
    case rosidl_typesupport_introspection_c__ROS_TYPE_WSTRING:
      return INT2DDS_FIELD_WSTRING;
    default:
      return -1;
  }
}

Int2DdsRet
add_type_info_member(
  Int2DdsTypeInfo * type_info,
  const char * name,
  uint8_t ros_type,
  bool is_array,
  size_t array_size,
  bool is_upper_bound,
  bool is_key,
  const void * members)
{
  if (name == nullptr || type_info == nullptr || members != nullptr) {
    return INT2DDS_RET_UNSUPPORTED;
  }

  const int32_t field_type = ros_type_to_int2dds_field(ros_type);
  if (field_type < 0) {
    return INT2DDS_RET_UNSUPPORTED;
  }

  const int32_t flags = is_key ? INT2DDS_MEMBER_KEY : 0;
  if (!is_array) {
    return int2dds_type_info_add_field(type_info, name, field_type, flags);
  }

  if (is_upper_bound || array_size == 0) {
    const uint32_t bound = is_upper_bound ? static_cast<uint32_t>(array_size) : 0U;
    return int2dds_type_info_add_sequence_field(type_info, name, field_type, bound, flags);
  }

  return int2dds_type_info_add_array_field(
    type_info, name, field_type, static_cast<uint32_t>(array_size), flags);
}

bool
build_type_info_from_introspection(
  const rosidl_message_type_support_t * introspection_ts,
  const std::string & dds_type_name,
  Int2DdsTypeInfo ** type_info_out)
{
  if (introspection_ts == nullptr || introspection_ts->data == nullptr ||
    type_info_out == nullptr)
  {
    return false;
  }

  *type_info_out = nullptr;
  Int2DdsRet dds_ret = int2dds_type_info_create(
    dds_type_name.c_str(), rmw_int2dds_cpp::INT2DDS_EXTENSIBILITY_APPENDABLE, type_info_out);
  if (dds_ret != INT2DDS_RET_OK || *type_info_out == nullptr) {
    return false;
  }

  auto cleanup = [&]() {
      if (*type_info_out != nullptr) {
        int2dds_type_info_destroy(*type_info_out);
        *type_info_out = nullptr;
      }
    };

  if (std::strcmp(
      introspection_ts->typesupport_identifier,
      rosidl_typesupport_introspection_c__identifier) == 0)
  {
    auto * members =
      static_cast<const rosidl_typesupport_introspection_c__MessageMembers *>(
      introspection_ts->data);
    if (members == nullptr) {
      cleanup();
      return false;
    }
    for (uint32_t i = 0; i < members->member_count_; ++i) {
      const auto & member = members->members_[i];
      dds_ret = add_type_info_member(
        *type_info_out,
        member.name_,
        member.type_id_,
        member.is_array_,
        member.array_size_,
        member.is_upper_bound_,
        false,
        member.members_);
      if (dds_ret != INT2DDS_RET_OK) {
        cleanup();
        return false;
      }
    }
    return true;
  }

  if (std::strcmp(
      introspection_ts->typesupport_identifier,
      rosidl_typesupport_introspection_cpp::typesupport_identifier) == 0)
  {
    auto * members =
      static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(introspection_ts->
      data);
    if (members == nullptr) {
      cleanup();
      return false;
    }
    for (uint32_t i = 0; i < members->member_count_; ++i) {
      const auto & member = members->members_[i];
      dds_ret = add_type_info_member(
        *type_info_out,
        member.name_,
        member.type_id_,
        member.is_array_,
        member.array_size_,
        member.is_upper_bound_,
        false,
        member.members_);
      if (dds_ret != INT2DDS_RET_OK) {
        cleanup();
        return false;
      }
    }
    return true;
  }

  cleanup();
  return false;
}

[[maybe_unused]] Int2DdsRet
create_topic_with_introspection_type_info(
  const Int2DdsParticipant * participant,
  const std::string & dds_topic_name,
  const std::string & dds_type_name,
  const rosidl_message_type_support_t * introspection_ts,
  Int2DdsTopic ** topic_out)
{
  Int2DdsTypeInfo * type_info = nullptr;
  if (!build_type_info_from_introspection(introspection_ts, dds_type_name, &type_info)) {
    return INT2DDS_RET_UNSUPPORTED;
  }

  const Int2DdsRet dds_ret = int2dds_create_topic_with_type_info(
    participant, dds_topic_name.c_str(), type_info, nullptr, topic_out);
  int2dds_type_info_destroy(type_info);
  return dds_ret;
}

bool
populate_field_descriptors(
  const rosidl_message_type_support_t * introspection_ts,
  TopicFieldDescriptors & descriptors)
{
  if (introspection_ts == nullptr || introspection_ts->data == nullptr) {
    return false;
  }

  if (std::strcmp(
      introspection_ts->typesupport_identifier,
      rosidl_typesupport_introspection_c__identifier) == 0)
  {
    auto * members =
      static_cast<const rosidl_typesupport_introspection_c__MessageMembers *>(
      introspection_ts->data);
    if (members == nullptr) {
      return false;
    }
    for (uint32_t i = 0; i < members->member_count_; ++i) {
      const auto & member = members->members_[i];
      if (!append_field_descriptor(
          member.name_,
          member.type_id_,
          member.is_array_,
          member.is_upper_bound_,
          false,
          descriptors))
      {
        return false;
      }
    }
  } else if (std::strcmp(  // NOLINT(readability/braces): multi-line condition, ament style
      introspection_ts->typesupport_identifier,
      rosidl_typesupport_introspection_cpp::typesupport_identifier) == 0)
  {
    auto * members =
      static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(introspection_ts->
      data);
    if (members == nullptr) {
      return false;
    }
    for (uint32_t i = 0; i < members->member_count_; ++i) {
      const auto & member = members->members_[i];
      if (!append_field_descriptor(
          member.name_,
          member.type_id_,
          member.is_array_,
          member.is_upper_bound_,
          false,
          descriptors))
      {
        return false;
      }
    }
  } else {
    return false;
  }

  descriptors.name_ptrs.reserve(descriptors.names.size());
  for (const auto & name : descriptors.names) {
    descriptors.name_ptrs.push_back(name.c_str());
  }
  return true;
}

std::string
gid_to_hex(const rmw_gid_t & gid)
{
  std::ostringstream stream;
  stream << std::hex;
  for (size_t i = 0; i < RMW_GID_STORAGE_SIZE; ++i) {
    stream.width(2);
    stream.fill('0');
    stream << static_cast<unsigned int>(gid.data[i]);
  }
  return stream.str();
}

std::string
make_content_filtered_topic_name(const rmw_int2dds_cpp::SubscriptionData * sub_data)
{
  return rmw_int2dds_cpp::ros_topic_to_dds_topic(sub_data->topic_name) +
         "__cft_" + gid_to_hex(sub_data->gid);
}

Int2DdsDataReaderQos *
create_reader_qos(const rmw_qos_profile_t & qos_policies, const std::string & type_hash_user_data)
{
  Int2DdsDataReaderQos * reader_qos = nullptr;
  int2dds_datareader_qos_create_default(&reader_qos);

  if (reader_qos == nullptr) {
    return nullptr;
  }

  rmw_int2dds_cpp::apply_type_hash_user_data(reader_qos, type_hash_user_data);

  if (qos_policies.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
    int2dds_datareader_qos_set_reliability(
      reader_qos, INT2DDS_QOS_RELIABILITY_RELIABLE, 100000000);
  } else {
    int2dds_datareader_qos_set_reliability(
      reader_qos, INT2DDS_QOS_RELIABILITY_BEST_EFFORT, 0);
  }

  if (qos_policies.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL) {
    int2dds_datareader_qos_set_durability(
      reader_qos, INT2DDS_QOS_DURABILITY_TRANSIENT_LOCAL);
  } else {
    int2dds_datareader_qos_set_durability(
      reader_qos, INT2DDS_QOS_DURABILITY_VOLATILE);
  }

  if (!is_unspecified_duration(qos_policies.deadline) &&
    !is_best_available_deadline(qos_policies.deadline))
  {
    int2dds_datareader_qos_set_deadline(reader_qos, duration_to_ns(qos_policies.deadline));
  }

  if (is_explicit_liveliness_policy(qos_policies.liveliness) ||
    !is_unspecified_duration(qos_policies.liveliness_lease_duration))
  {
    int32_t liveliness_kind = INT2DDS_QOS_LIVELINESS_AUTOMATIC;
    int64_t lease_duration_ns = 0;
    Int2DdsRet liveliness_ret = int2dds_datareader_qos_get_liveliness(
      reader_qos, &liveliness_kind, &lease_duration_ns);
    if (liveliness_ret != INT2DDS_RET_OK) {
      liveliness_kind = INT2DDS_QOS_LIVELINESS_AUTOMATIC;
      lease_duration_ns = 0;
    }

    if (is_explicit_liveliness_policy(qos_policies.liveliness)) {
      liveliness_kind = liveliness_to_int2dds(qos_policies.liveliness);
    }
    if (!is_unspecified_duration(qos_policies.liveliness_lease_duration)) {
      lease_duration_ns = duration_to_ns(qos_policies.liveliness_lease_duration);
    }

    int2dds_datareader_qos_set_liveliness(reader_qos, liveliness_kind, lease_duration_ns);
  }

  if (qos_policies.history == RMW_QOS_POLICY_HISTORY_KEEP_ALL) {
    int2dds_datareader_qos_set_history(reader_qos, INT2DDS_QOS_HISTORY_KEEP_ALL, 0);
  } else {
    size_t depth = qos_policies.depth;
    if (depth == 0) {
      depth = 1;
    }
    int2dds_datareader_qos_set_history(reader_qos, INT2DDS_QOS_HISTORY_KEEP_LAST, depth);
  }

  return reader_qos;
}

void
destroy_subscription_reader_entities(
  rmw_int2dds_cpp::ContextData * context_data,
  rmw_int2dds_cpp::SubscriptionData * sub_data)
{
  if (sub_data == nullptr || context_data == nullptr) {
    return;
  }

  rmw_int2dds_cpp::waitset_registry_clean_caches();
  if (sub_data->status_condition != nullptr) {
    int2dds_statuscondition_delete(sub_data->status_condition);
    sub_data->status_condition = nullptr;
  }

  if (sub_data->datareader != nullptr) {
    int2dds_delete_datareader(sub_data->datareader);
    sub_data->datareader = nullptr;
  }

  if (sub_data->content_filtered_topic != nullptr) {
    int2dds_delete_contentfilteredtopic(sub_data->content_filtered_topic);
    sub_data->content_filtered_topic = nullptr;
  }
}

Int2DdsRet
create_subscription_reader(
  rmw_int2dds_cpp::ContextData * context_data,
  rmw_int2dds_cpp::SubscriptionData * sub_data)
{
  if (context_data == nullptr || sub_data == nullptr) {
    return INT2DDS_RET_INVALID_ARGUMENT;
  }

  Int2DdsDataReaderQos * reader_qos = create_reader_qos(
    sub_data->qos,
    rmw_int2dds_cpp::encode_message_type_hash_user_data(sub_data->type_support));
  if (reader_qos == nullptr) {
    return INT2DDS_RET_ERROR;
  }

  // The listener goes in with the create call so a match made while the
  // reader is created is already counted. A recreated reader starts unmatched.
  {
    std::lock_guard<std::mutex> lock(sub_data->matched_count_mutex);
    sub_data->matched_current = 0;
  }
  Int2DdsDataReaderListener reader_listener{};
  uint32_t reader_listener_mask = 0;
  rmw_int2dds_cpp::build_subscription_listener(sub_data, &reader_listener, &reader_listener_mask);

  Int2DdsRet dds_ret = INT2DDS_RET_ERROR;
  if (sub_data->content_filter_expression.empty()) {
    dds_ret = int2dds_create_datareader(
      context_data->default_subscriber,
      sub_data->topic,
      reader_qos,
      &reader_listener,
      reader_listener_mask,
      &sub_data->datareader);
  } else {
    std::vector<const char *> parameter_ptrs;
    parameter_ptrs.reserve(sub_data->content_filter_parameters.size());
    for (const auto & parameter : sub_data->content_filter_parameters) {
      parameter_ptrs.push_back(parameter.c_str());
    }

    std::string cft_name = make_content_filtered_topic_name(sub_data);
    dds_ret = int2dds_create_contentfilteredtopic(
      context_data->participant,
      cft_name.c_str(),
      sub_data->topic,
      sub_data->content_filter_expression.c_str(),
      parameter_ptrs.empty() ? nullptr : parameter_ptrs.data(),
      parameter_ptrs.size(),
      &sub_data->content_filtered_topic);
    if (dds_ret == INT2DDS_RET_OK) {
      dds_ret = int2dds_create_datareader_cft(
        context_data->default_subscriber,
        sub_data->content_filtered_topic,
        reader_qos,
        &reader_listener,
        reader_listener_mask,
        &sub_data->datareader);
      if (dds_ret != INT2DDS_RET_OK && sub_data->content_filtered_topic != nullptr) {
        int2dds_delete_contentfilteredtopic(sub_data->content_filtered_topic);
        sub_data->content_filtered_topic = nullptr;
      }
    }
  }

  int2dds_datareader_qos_destroy(reader_qos);
  return dds_ret;
}

rmw_ret_t
set_content_filter_options(
  rmw_int2dds_cpp::SubscriptionData * sub_data,
  const rmw_subscription_content_filter_options_t * options)
{
  if (sub_data == nullptr || options == nullptr) {
    return RMW_RET_INVALID_ARGUMENT;
  }

  sub_data->content_filter_expression.clear();
  sub_data->content_filter_parameters.clear();

  if (!content_filter_enabled(options)) {
    return RMW_RET_OK;
  }

  sub_data->content_filter_expression = options->filter_expression;
  sub_data->content_filter_parameters.reserve(options->expression_parameters.size);
  for (size_t i = 0; i < options->expression_parameters.size; ++i) {
    const char * value = options->expression_parameters.data[i];
    sub_data->content_filter_parameters.emplace_back(value == nullptr ? "" : value);
  }

  return RMW_RET_OK;
}

}  // namespace

extern "C"
{
rmw_subscription_t *
rmw_create_subscription(
  const rmw_node_t * node,
  const rosidl_message_type_support_t * type_support,
  const char * topic_name,
  const rmw_qos_profile_t * qos_policies,
  const rmw_subscription_options_t * subscription_options)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(type_support, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(topic_name, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(qos_policies, nullptr);
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription_options, nullptr);

  if (node->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("node not from this implementation");
    return nullptr;
  }

  // int2dds does not expose per-endpoint network flows (see
  // rmw_subscription_get_network_flow_endpoints), so a strict requirement for
  // unique ones cannot be honoured and must be reported as an error rather than
  // silently ignored.
  if (subscription_options->require_unique_network_flow_endpoints ==
    RMW_UNIQUE_NETWORK_FLOW_ENDPOINTS_STRICTLY_REQUIRED)
  {
    RMW_SET_ERROR_MSG("Unique network flow endpoints are not supported by rmw_int2dds_cpp");
    return nullptr;
  }

  if (!qos_policies->avoid_ros_namespace_conventions) {
    int validation_result = 0;
    rmw_ret_t ret = rmw_validate_full_topic_name(topic_name, &validation_result, nullptr);
    if (ret != RMW_RET_OK) {
      return nullptr;
    }
    if (validation_result != RMW_TOPIC_VALID) {
      RMW_SET_ERROR_MSG("invalid topic name");
      return nullptr;
    }
  }

  if (has_unknown_qos_policy(*qos_policies)) {
    RMW_SET_ERROR_MSG("unknown QoS policy is invalid for subscription");
    return nullptr;
  }

  // Resolve any BEST_AVAILABLE policies against existing publishers on this topic
  // (Jazzy feature). No-op when no policy is set to best-available.
  rmw_qos_profile_t adapted_qos = *qos_policies;
  rmw_ret_t best_available_ret =
    rmw_dds_common::qos_profile_get_best_available_for_topic_subscription(
    node, topic_name, &adapted_qos, rmw_get_publishers_info_by_topic);
  if (best_available_ret != RMW_RET_OK) {
    return nullptr;
  }

  const rmw_qos_profile_t actual_qos = resolve_system_default_qos(adapted_qos);

  auto * node_data = static_cast<rmw_int2dds_cpp::NodeData *>(node->data);
  if (node_data == nullptr || node_data->context_data == nullptr) {
    RMW_SET_ERROR_MSG("node data is null");
    return nullptr;
  }

  auto * context_data = node_data->context_data;
  if (context_data->is_shutdown) {
    RMW_SET_ERROR_MSG("context already shutdown");
    return nullptr;
  }

  // Get the introspection type support
  const rosidl_message_type_support_t * introspection_ts =
    get_message_typesupport_handle(
    type_support, rosidl_typesupport_introspection_c__identifier);
  if (introspection_ts == nullptr) {
    // The introspection_c lookup fails (and sets an rmw error) for C++ typesupport
    // messages. Clear it before the fallback so a recovered lookup leaves no stale
    // error that would later surface from unrelated error paths.
    rmw_reset_error();
    introspection_ts = get_message_typesupport_handle(
      type_support, rosidl_typesupport_introspection_cpp::typesupport_identifier);
  }
  if (introspection_ts == nullptr) {
    RMW_SET_ERROR_MSG("failed to get introspection type support");
    return nullptr;
  }

  // Create subscription data
  auto * sub_data = new (std::nothrow) rmw_int2dds_cpp::SubscriptionData();
  if (sub_data == nullptr) {
    RMW_SET_ERROR_MSG("failed to allocate subscription data");
    return nullptr;
  }

  sub_data->type_support = introspection_ts;
  sub_data->qos = actual_qos;
  sub_data->gid = rmw_int2dds_cpp::generate_subscription_gid();
  sub_data->node_data = node_data;
  sub_data->ignore_local_publications = subscription_options->ignore_local_publications;
  sub_data->topic_name = topic_name;
  sub_data->type_name = rmw_int2dds_cpp::get_type_name(introspection_ts);
  std::string dds_type_name = rmw_int2dds_cpp::get_dds_type_name(introspection_ts);

  if (diag_rmw_qos_enabled()) {
    RCUTILS_LOG_INFO_NAMED(
      "rmw_int2dds_cpp",
      "create_subscription topic=%s reliability=%d durability=%d history=%d depth=%zu "
      "deadline_ns=%" PRId64 " liveliness=%d lease_ns=%" PRId64 "",
      topic_name,
      static_cast<int>(actual_qos.reliability),
      static_cast<int>(actual_qos.durability),
      static_cast<int>(actual_qos.history),
      actual_qos.depth,
      duration_to_ns(actual_qos.deadline),
      static_cast<int>(actual_qos.liveliness),
      duration_to_ns(actual_qos.liveliness_lease_duration));
  }

  // Convert ROS topic name to DDS topic name
  std::string dds_topic_name = rmw_int2dds_cpp::ros_topic_to_dds_topic(
    topic_name, qos_policies->avoid_ros_namespace_conventions);

  if (subscription_options->content_filter_options != nullptr) {
    rmw_ret_t cft_ret = set_content_filter_options(
      sub_data, subscription_options->content_filter_options);
    if (cft_ret != RMW_RET_OK) {
      delete sub_data;
      RMW_SET_ERROR_MSG("failed to store content filter options");
      return nullptr;
    }
  }

  // Create DDS Topic
  Int2DdsRet dds_ret = INT2DDS_RET_ERROR;
  bool cft_topic_created = false;
  if (!sub_data->content_filter_expression.empty()) {
    TopicFieldDescriptors descriptors;
    if (populate_field_descriptors(introspection_ts, descriptors)) {
      std::unique_ptr<bool[]> field_is_key(new bool[descriptors.is_key.size()]);
      for (size_t i = 0; i < descriptors.is_key.size(); ++i) {
        field_is_key[i] = descriptors.is_key[i] != 0U;
      }

      dds_ret = int2dds_create_topic_with_field_descriptors(
        context_data->participant,
        dds_topic_name.c_str(),
        dds_type_name.c_str(),
        rmw_int2dds_cpp::INT2DDS_EXTENSIBILITY_MUTABLE,
        nullptr,
        descriptors.name_ptrs.data(),
        descriptors.types.data(),
        field_is_key.get(),
        descriptors.names.size(),
        &sub_data->topic);
      cft_topic_created = (dds_ret == INT2DDS_RET_OK);
    }

    if (!cft_topic_created) {
      // Content filtering is unsupported for this type/expression in the
      // underlying middleware. Per the rmw contract, fall back to a plain
      // (unfiltered) subscription rather than failing creation; is_cft_enabled
      // will report false so callers know the filter was not applied.
      sub_data->content_filter_expression.clear();
      sub_data->content_filter_parameters.clear();
    }
  }

  if (!cft_topic_created) {
    dds_ret = int2dds_create_topic(
      context_data->participant,
      dds_topic_name.c_str(),
      dds_type_name.c_str(),
      rmw_int2dds_cpp::INT2DDS_EXTENSIBILITY_MUTABLE,
      nullptr,  // Use default topic QoS
      &sub_data->topic);
  }

  if (dds_ret != INT2DDS_RET_OK) {
    delete sub_data;
    RMW_SET_ERROR_MSG("failed to create DDS topic");
    return nullptr;
  }

  // Create DataReader
  dds_ret = create_subscription_reader(context_data, sub_data);
  if (dds_ret != INT2DDS_RET_OK) {
    int2dds_delete_topic(sub_data->topic);
    delete sub_data;
    RMW_SET_ERROR_MSG("failed to create DataReader");
    return nullptr;
  }

  // Adopt the real DDS endpoint GUID as the rmw gid (see rmw_create_publisher),
  // so local and remote views agree on endpoint identity.
  {
    uint8_t endpoint_guid[16];
    if (int2dds_datareader_get_guid(sub_data->datareader, &endpoint_guid) == INT2DDS_RET_OK) {
      std::memcpy(sub_data->gid.data, endpoint_guid, RMW_GID_STORAGE_SIZE);
    }
  }

  // Allocate RMW subscription
  rmw_subscription_t * subscription = rmw_subscription_allocate();
  if (subscription == nullptr) {
    int2dds_delete_datareader(sub_data->datareader);
    int2dds_delete_topic(sub_data->topic);
    delete sub_data;
    RMW_SET_ERROR_MSG("failed to allocate subscription");
    return nullptr;
  }

  subscription->implementation_identifier = rmw_int2dds_cpp::implementation_identifier;
  subscription->data = sub_data;
  subscription->topic_name = rcutils_strdup(topic_name, node->context->options.allocator);
  subscription->options = *subscription_options;
  subscription->can_loan_messages = false;
  subscription->is_cft_enabled = !sub_data->content_filter_expression.empty();
#if __has_include("rmw/get_service_endpoint_info.h")
  // Lyrical+ field (rmw 7.10): int2dds creates DDS content-filtered topics natively.
  // options.acceptable_buffer_backends (same release) needs no handling here: this
  // RMW only ever delivers CPU buffers, and CPU is always implicitly acceptable.
  subscription->is_cft_supported = true;
#endif

  if (subscription->topic_name == nullptr) {
    rmw_subscription_free(subscription);
    int2dds_delete_datareader(sub_data->datareader);
    int2dds_delete_topic(sub_data->topic);
    delete sub_data;
    RMW_SET_ERROR_MSG("failed to allocate topic name");
    return nullptr;
  }

  // Track subscription in node
  {
    std::lock_guard<std::mutex> lock(node_data->entities_mutex);
    node_data->subscriptions.push_back(sub_data->gid);
  }

  // Notify graph-change waiters that this subscription was added.
  rmw_int2dds_cpp::trigger_graph_guard_condition(context_data);

  // Standard rmw_dds_common graph: register the reader entity + node association.
  if (context_data->common) {
    rosidl_type_hash_t type_hash{};
    if (type_support->get_type_hash_func != nullptr) {
      const rosidl_type_hash_t * h = type_support->get_type_hash_func(type_support);
      if (h != nullptr) {
        type_hash = *h;
      }
    }
    rmw_int2dds_cpp::common_add_local_entity(
      context_data, sub_data->gid, dds_topic_name, sub_data->type_name,
      type_hash, sub_data->qos, /*is_reader=*/true);
    context_data->common->add_subscriber_graph(
      sub_data->gid, node_data->name, node_data->namespace_);
  }

  return subscription;
}

rmw_ret_t
rmw_destroy_subscription(rmw_node_t * node, rmw_subscription_t * subscription)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(node, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);

  if (node->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("node not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  if (subscription->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("subscription not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * node_data = static_cast<rmw_int2dds_cpp::NodeData *>(node->data);
  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);

  if (node_data == nullptr || sub_data == nullptr) {
    RMW_SET_ERROR_MSG("data is null");
    return RMW_RET_ERROR;
  }

  auto * context_data = node_data->context_data;

  // Remove from node's subscription list
  {
    std::lock_guard<std::mutex> lock(node_data->entities_mutex);
    auto & subs = node_data->subscriptions;
    for (auto it = subs.begin(); it != subs.end(); ++it) {
      if (std::memcmp(it->data, sub_data->gid.data, RMW_GID_STORAGE_SIZE) == 0) {
        subs.erase(it);
        break;
      }
    }
  }

  // Notify graph-change waiters that this subscription was removed.
  if (context_data != nullptr) {
    rmw_int2dds_cpp::trigger_graph_guard_condition(context_data);
  }

  // Standard rmw_dds_common graph: withdraw the reader entity + node association.
  if (context_data != nullptr && context_data->common) {
    rmw_int2dds_cpp::common_remove_local_entity(context_data, sub_data->gid, /*is_reader=*/true);
    context_data->common->remove_subscriber_graph(
      sub_data->gid, node_data->name, node_data->namespace_);
  }

  // Delete DDS entities
  destroy_subscription_reader_entities(context_data, sub_data);

  if (sub_data->topic != nullptr && context_data != nullptr) {
    int2dds_delete_topic(sub_data->topic);
  }

  // Free topic name
  if (subscription->topic_name != nullptr && node->context != nullptr) {
    node->context->options.allocator.deallocate(
      const_cast<char *>(subscription->topic_name),
      node->context->options.allocator.state);
  }

  // Reclaim EventData that rcl never finalized (it never calls
  // rmw_event_fini), which otherwise leaks one object per event type on every
  // subscription create/destroy churn. The waitset caches were cleaned above.
  {
    std::lock_guard<std::mutex> guard(sub_data->event_mutex);
    for (auto * ev : sub_data->events) {
      rmw_int2dds_cpp::free_event_data(ev);
    }
    sub_data->events.clear();
  }
  // As in rmw_destroy_publisher: the reader is deleted and the waitset caches
  // were cleaned.
  rmw_int2dds_cpp::delete_event_guards(sub_data->event_states);

  delete sub_data;
  rmw_subscription_free(subscription);

  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_count_matched_publishers(
  const rmw_subscription_t * subscription,
  size_t * publisher_count)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(publisher_count, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("subscription not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);
  if (sub_data == nullptr || sub_data->datareader == nullptr) {
    RMW_SET_ERROR_MSG("subscription data is null");
    return RMW_RET_ERROR;
  }

  // See rmw_publisher_count_matched_subscriptions.
  std::lock_guard<std::mutex> lock(sub_data->matched_count_mutex);
  *publisher_count = sub_data->matched_current;
  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_get_actual_qos(
  const rmw_subscription_t * subscription,
  rmw_qos_profile_t * qos)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(qos, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("subscription not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);
  if (sub_data == nullptr) {
    RMW_SET_ERROR_MSG("subscription data is null");
    return RMW_RET_ERROR;
  }

  *qos = sub_data->qos;
  // Report concrete values for system-default/unknown policies on a copy only.
  rmw_int2dds_cpp::resolve_actual_qos(qos);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_set_content_filter(
  rmw_subscription_t * subscription,
  const rmw_subscription_content_filter_options_t * options)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(options, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("subscription not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);
  if (sub_data == nullptr || sub_data->node_data == nullptr ||
    sub_data->node_data->context_data == nullptr)
  {
    RMW_SET_ERROR_MSG("subscription data is null");
    return RMW_RET_ERROR;
  }

  auto * context_data = sub_data->node_data->context_data;

  std::string previous_expression = sub_data->content_filter_expression;
  std::vector<std::string> previous_parameters = sub_data->content_filter_parameters;
  const bool filter_enabled = content_filter_enabled(options);
  const bool has_cft_reader = sub_data->content_filtered_topic != nullptr;

  rmw_ret_t options_ret = set_content_filter_options(sub_data, options);
  if (options_ret != RMW_RET_OK) {
    return options_ret;
  }

  if (has_cft_reader && filter_enabled) {
    std::vector<const char *> parameter_ptrs;
    parameter_ptrs.reserve(sub_data->content_filter_parameters.size());
    for (const auto & parameter : sub_data->content_filter_parameters) {
      parameter_ptrs.push_back(parameter.c_str());
    }

    Int2DdsRet update_ret = INT2DDS_RET_ERROR;
    if (!previous_expression.empty() &&
      std::strcmp(options->filter_expression, previous_expression.c_str()) == 0)
    {
      update_ret = int2dds_contentfilteredtopic_set_expression_parameters(
        sub_data->content_filtered_topic,
        parameter_ptrs.empty() ? nullptr : parameter_ptrs.data(),
        parameter_ptrs.size());
    } else {
      update_ret = int2dds_contentfilteredtopic_set_filter_expression(
        sub_data->content_filtered_topic,
        sub_data->content_filter_expression.c_str(),
        parameter_ptrs.empty() ? nullptr : parameter_ptrs.data(),
        parameter_ptrs.size());
    }

    if (update_ret == INT2DDS_RET_OK) {
      Int2DdsRet enable_ret = int2dds_contentfilteredtopic_set_enabled(
        sub_data->content_filtered_topic, true);
      if (enable_ret == INT2DDS_RET_OK) {
        subscription->is_cft_enabled = true;
        return RMW_RET_OK;
      }
    }
  }

  if (has_cft_reader && !filter_enabled) {
    Int2DdsRet disable_ret = int2dds_contentfilteredtopic_set_enabled(
      sub_data->content_filtered_topic, false);
    if (disable_ret == INT2DDS_RET_OK) {
      subscription->is_cft_enabled = !sub_data->content_filter_expression.empty();
      return RMW_RET_OK;
    }
  }

  if (!has_cft_reader && !filter_enabled) {
    // This subscription has no content-filtered reader, so it does not support
    // content filtering at all. Report UNSUPPORTED consistently for every filter
    // operation (matching the rmw contract and the get/set-with-filter paths)
    // instead of silently succeeding on an empty filter.
    subscription->is_cft_enabled = false;
    return RMW_RET_UNSUPPORTED;
  }

  if (!has_cft_reader && filter_enabled) {
    // The subscription was created without a content-filtered reader (the
    // middleware could not provide one for this type/expression). Turning a
    // plain subscription into a filtered one at runtime is therefore not
    // supported; restore the prior unfiltered state and report it as such.
    sub_data->content_filter_expression = previous_expression;
    sub_data->content_filter_parameters = previous_parameters;
    subscription->is_cft_enabled = !previous_expression.empty();
    return RMW_RET_UNSUPPORTED;
  }

  destroy_subscription_reader_entities(context_data, sub_data);
  Int2DdsRet dds_ret = create_subscription_reader(context_data, sub_data);
  if (dds_ret != INT2DDS_RET_OK) {
    sub_data->content_filter_expression = previous_expression;
    sub_data->content_filter_parameters = previous_parameters;
    dds_ret = create_subscription_reader(context_data, sub_data);
    if (dds_ret != INT2DDS_RET_OK) {
      RMW_SET_ERROR_MSG("failed to recreate DataReader after content filter update rollback");
      return RMW_RET_ERROR;
    }
    subscription->is_cft_enabled = !sub_data->content_filter_expression.empty();
    // The middleware could not apply the requested content filter; the previous
    // (unfiltered) reader has been restored. Report this as unsupported rather
    // than a hard error, matching the rmw contract exercised by test_subscription
    // (no_content_filter_set / set_content_filter else-branch).
    return RMW_RET_UNSUPPORTED;
  }

  subscription->is_cft_enabled = !sub_data->content_filter_expression.empty();
  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_get_content_filter(
  const rmw_subscription_t * subscription,
  rcutils_allocator_t * allocator,
  rmw_subscription_content_filter_options_t * options)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(allocator, RMW_RET_INVALID_ARGUMENT);
  RMW_CHECK_ARGUMENT_FOR_NULL(options, RMW_RET_INVALID_ARGUMENT);

  if (subscription->implementation_identifier != rmw_int2dds_cpp::implementation_identifier) {
    RMW_SET_ERROR_MSG("subscription not from this implementation");
    return RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
  }

  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);
  if (sub_data == nullptr) {
    RMW_SET_ERROR_MSG("subscription data is null");
    return RMW_RET_ERROR;
  }

  // No content filter configured on this subscription: report it as unsupported
  // rather than returning an empty filter, matching the rmw contract exercised
  // by test_subscription (no_content_filter_get / get_content_filter else-branch).
  if (sub_data->content_filter_expression.empty()) {
    return RMW_RET_UNSUPPORTED;
  }

  *options = rmw_get_zero_initialized_content_filter_options();

  if (sub_data->content_filter_expression.empty()) {
    RMW_SET_ERROR_MSG("subscription has no content filter");
    return RMW_RET_UNSUPPORTED;
  }

  std::vector<const char *> parameter_ptrs;
  parameter_ptrs.reserve(sub_data->content_filter_parameters.size());
  for (const auto & parameter : sub_data->content_filter_parameters) {
    parameter_ptrs.push_back(parameter.c_str());
  }

  return rmw_subscription_content_filter_options_init(
    sub_data->content_filter_expression.c_str(),
    parameter_ptrs.size(),
    parameter_ptrs.empty() ? nullptr : parameter_ptrs.data(),
    allocator,
    options);
}

rmw_ret_t
rmw_init_subscription_allocation(
  const rosidl_message_type_support_t * type_support,
  const rosidl_runtime_c__Sequence__bound * message_bounds,
  rmw_subscription_allocation_t * allocation)
{
  (void)type_support;
  (void)message_bounds;
  (void)allocation;
  RMW_SET_ERROR_MSG("rmw_init_subscription_allocation is not supported by rmw_int2dds_cpp");
  return RMW_RET_UNSUPPORTED;
}

rmw_ret_t
rmw_fini_subscription_allocation(rmw_subscription_allocation_t * allocation)
{
  (void)allocation;
  RMW_SET_ERROR_MSG("rmw_fini_subscription_allocation is not supported by rmw_int2dds_cpp");
  return RMW_RET_UNSUPPORTED;
}

rmw_ret_t
rmw_subscription_set_on_new_message_callback(
  rmw_subscription_t * subscription,
  rmw_event_callback_t callback,
  const void * user_data)
{
  RMW_CHECK_ARGUMENT_FOR_NULL(subscription, RMW_RET_INVALID_ARGUMENT);
  auto * sub_data = static_cast<rmw_int2dds_cpp::SubscriptionData *>(subscription->data);
  if (sub_data == nullptr) {
    RMW_SET_ERROR_MSG("subscription data is null");
    return RMW_RET_ERROR;
  }
  // A KEEP_LAST reader holds at most depth messages, so never report more than
  // that as pending when the callback is registered.
  const size_t backlog_limit =
    sub_data->qos.history == RMW_QOS_POLICY_HISTORY_KEEP_LAST ? sub_data->qos.depth : 0;
  rmw_int2dds_cpp::set_callback_slot(
    sub_data->listener_mutex, sub_data->new_message_slot, callback, user_data, backlog_limit);
  rmw_int2dds_cpp::refresh_subscription_listener(sub_data);
  return RMW_RET_OK;
}

rmw_ret_t
rmw_subscription_get_network_flow_endpoints(
  const rmw_subscription_t * subscription,
  rcutils_allocator_t * allocator,
  rmw_network_flow_endpoint_array_t * network_flow_endpoint_array)
{
  (void)subscription;
  (void)allocator;
  (void)network_flow_endpoint_array;
  // Not supported by int2dds
  RMW_SET_ERROR_MSG("rmw_subscription_get_network_flow_endpoints is not supported");
  return RMW_RET_UNSUPPORTED;
}
}  // extern "C"
