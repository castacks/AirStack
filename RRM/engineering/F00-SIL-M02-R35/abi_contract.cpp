// R35 compile-only check of proposed observational hook signatures. Never run.
#include <rcl/client.h>
#include <rcl/service.h>
#include <rclcpp/client.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <tracetools/tracetools.h>
#include <type_traits>
#include <cstdint>
using Send = rcl_ret_t (*)(const rcl_client_t *,const void *,int64_t *);
using TakeClient = rcl_ret_t (*)(const rcl_client_t *,rmw_service_info_t *,void *);
using TakeServer = rcl_ret_t (*)(const rcl_service_t *,rmw_service_info_t *,void *);
using Respond = rcl_ret_t (*)(const rcl_service_t *,rmw_request_id_t *,void *);
static_assert(std::is_same_v<decltype(&rcl_send_request),Send>);
static_assert(std::is_same_v<decltype(&rcl_take_response_with_info),TakeClient>);
static_assert(std::is_same_v<decltype(&rcl_take_request_with_info),TakeServer>);
static_assert(std::is_same_v<decltype(&rcl_send_response),Respond>);
static_assert(std::is_same_v<decltype(&ros_trace_callback_start),void (*)(const void *,const bool)>);
static_assert(std::is_same_v<decltype(&ros_trace_callback_end),void (*)(const void *)>);
static_assert(std::is_same_v<decltype(&ros_trace_rclcpp_service_callback_added),void (*)(const void *,const void *)>);
using Future=rclcpp::Client<rcl_interfaces::srv::GetParameters>::FutureAndRequestId;
static_assert(std::is_same_v<decltype(Future::request_id),int64_t>);
static_assert(sizeof(rmw_request_id_t::writer_guid)==16);
