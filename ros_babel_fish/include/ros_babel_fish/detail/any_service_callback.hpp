// Copyright (c) 2022 Stefan Fabian. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.

#ifndef ROS_BABEL_FISH_BABEL_FISH_ANY_SERVICE_CALLBACK_HPP
#define ROS_BABEL_FISH_BABEL_FISH_ANY_SERVICE_CALLBACK_HPP

#include "ros_babel_fish/messages/compound_message.hpp"

#include <rclcpp/any_service_callback.hpp>
#include <rclcpp/any_subscription_callback.hpp>

namespace ros_babel_fish
{
class BabelFishService;

/**
 * Designed to be compatible with rclcpp::AnyServiceCallback compatible callbacks with equivalent tracing support.
 */
class AnyServiceCallback
{
  template<typename CallbackT,
           typename std::enable_if<rclcpp::detail::can_be_nullptr<CallbackT>::value, int>::type = 0>
  bool isNullptr( CallbackT &&callback )
  {
    return !callback;
  }

  template<typename CallbackT,
           typename std::enable_if<!rclcpp::detail::can_be_nullptr<CallbackT>::value, int>::type = 0>
  constexpr bool isNullptr( CallbackT && )
  {
    return false;
  }

public:
  template<typename CallbackT>
  explicit AnyServiceCallback( CallbackT &&callback )
  {
    if ( isNullptr( callback ) ) {
      throw std::invalid_argument( "Service callback cannot be nullptr!" );
    }
    if constexpr ( rclcpp::function_traits::same_arguments<CallbackT, SharedPtrCallback>::value ) {
      callback_.template emplace<SharedPtrCallback>( callback );
    } else if constexpr ( rclcpp::function_traits::same_arguments<
                              CallbackT, SharedPtrWithRequestHeaderCallback>::value ) {
      callback_.template emplace<SharedPtrWithRequestHeaderCallback>( callback );
    } else if constexpr ( rclcpp::function_traits::same_arguments<
                              CallbackT, SharedPtrDeferResponseCallback>::value ) {
      callback_.template emplace<SharedPtrDeferResponseCallback>( callback );
    } else if constexpr ( rclcpp::function_traits::same_arguments<
                              CallbackT, SharedPtrDeferResponseCallbackWithServiceHandle>::value ) {
      callback_.template emplace<SharedPtrDeferResponseCallbackWithServiceHandle>( callback );
    } else if constexpr ( rclcpp::function_traits::same_arguments<CallbackT, ConstRefCallback>::value ) {
      callback_.template emplace<ConstRefCallback>( callback );
    } else if constexpr ( rclcpp::function_traits::same_arguments<
                              CallbackT, ConstRefWithRequestHeaderCallback>::value ) {
      callback_.template emplace<ConstRefWithRequestHeaderCallback>( callback );
    } else {
      static_assert( rclcpp::detail::always_false_v<CallbackT>,
                     "Invalid callback type passed to AnyServiceCallback!" );
    }
  }

  //! Dispatches the request to the registered callback.
  //! @return The filled response which the caller should send, or nullptr if the callback deferred
  //!   the response (a defer variant), in which case the caller must not send.
  std::shared_ptr<CompoundMessage> dispatch( const std::shared_ptr<BabelFishService> &service_handle,
                                             const std::shared_ptr<rmw_request_id_t> &request_header,
                                             std::shared_ptr<CompoundMessage> request,
                                             const MessageMembersIntrospection &response_type )
  {
    TRACETOOLS_TRACEPOINT( callback_start, static_cast<const void *>( this ), false );
    if ( std::holds_alternative<SharedPtrDeferResponseCallback>( callback_ ) ) {
      const auto &cb = std::get<SharedPtrDeferResponseCallback>( callback_ );
      cb( request_header, std::move( request ) );
      TRACETOOLS_TRACEPOINT( callback_end, static_cast<const void *>( this ) );
      return nullptr;
    }
    if ( std::holds_alternative<SharedPtrDeferResponseCallbackWithServiceHandle>( callback_ ) ) {
      const auto &cb = std::get<SharedPtrDeferResponseCallbackWithServiceHandle>( callback_ );
      cb( service_handle, request_header, std::move( request ) );
      TRACETOOLS_TRACEPOINT( callback_end, static_cast<const void *>( this ) );
      return nullptr;
    }
    auto response = CompoundMessage::make_shared( response_type );
    if ( std::holds_alternative<SharedPtrCallback>( callback_ ) ) {
      (void)request_header;
      const auto &cb = std::get<SharedPtrCallback>( callback_ );
      cb( std::move( request ), response );
    } else if ( std::holds_alternative<SharedPtrWithRequestHeaderCallback>( callback_ ) ) {
      const auto &cb = std::get<SharedPtrWithRequestHeaderCallback>( callback_ );
      cb( request_header, std::move( request ), response );
    } else if ( std::holds_alternative<ConstRefCallback>( callback_ ) ) {
      if ( request == nullptr ) {
        throw std::runtime_error( "dispatch called with a null request" );
      }
      const auto &cb = std::get<ConstRefCallback>( callback_ );
      cb( *request, *response );
    } else if ( std::holds_alternative<ConstRefWithRequestHeaderCallback>( callback_ ) ) {
      if ( request_header == nullptr || request == nullptr ) {
        throw std::runtime_error( "dispatch called with a null request header or request" );
      }
      const auto &cb = std::get<ConstRefWithRequestHeaderCallback>( callback_ );
      cb( *request_header, *request, *response );
    }
    TRACETOOLS_TRACEPOINT( callback_end, static_cast<const void *>( this ) );
    return response;
  }

  void register_callback_for_tracing()
  {
#ifndef TRACETOOLS_DISABLED
    std::visit(
        [this]( auto &&arg ) {
          if ( TRACETOOLS_TRACEPOINT_ENABLED( rclcpp_callback_register ) ) {
            char *symbol = tracetools::get_symbol( arg );
            TRACETOOLS_DO_TRACEPOINT( rclcpp_callback_register, static_cast<const void *>( this ),
                                      symbol );
            std::free( symbol );
          }
        },
        callback_ );
#endif // TRACETOOLS_DISABLED
  }

private:
  using SharedPtrCallback =
      std::function<void( std::shared_ptr<CompoundMessage>, std::shared_ptr<CompoundMessage> )>;
  using SharedPtrWithRequestHeaderCallback =
      std::function<void( std::shared_ptr<rmw_request_id_t>, std::shared_ptr<CompoundMessage>,
                          std::shared_ptr<CompoundMessage> )>;
  using SharedPtrDeferResponseCallback =
      std::function<void( std::shared_ptr<rmw_request_id_t>, std::shared_ptr<CompoundMessage> )>;
  using SharedPtrDeferResponseCallbackWithServiceHandle =
      std::function<void( std::shared_ptr<BabelFishService>, std::shared_ptr<rmw_request_id_t>,
                          std::shared_ptr<CompoundMessage> )>;
  using ConstRefCallback = std::function<void( const CompoundMessage &, CompoundMessage & )>;
  using ConstRefWithRequestHeaderCallback =
      std::function<void( const rmw_request_id_t &, const CompoundMessage &, CompoundMessage & )>;

  std::variant<SharedPtrCallback, SharedPtrWithRequestHeaderCallback,
               SharedPtrDeferResponseCallback, SharedPtrDeferResponseCallbackWithServiceHandle,
               ConstRefCallback, ConstRefWithRequestHeaderCallback>
      callback_;
};

} // namespace ros_babel_fish

#endif // ROS_BABEL_FISH_BABEL_FISH_ANY_SERVICE_CALLBACK_HPP
