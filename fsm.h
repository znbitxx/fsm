#ifndef UTILS_FSM_FSM_H
#define UTILS_FSM_FSM_H

#include <atomic>
#include <cstddef>
#include <functional>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>  // 【新增】提供 std::this_thread::yield() 支持
#include <unordered_map>
#include <utility>
#include <utils/ns.h>
#include <vector>

UTILS_NS_BEGIN

namespace fsm {

struct EmptyContext {};

enum class FsmResult {
    Handled,
    GuardRejected,
    Ignored,
    Unknown,
    FatalError
};

namespace detail {
    template <typename Enum>
    constexpr size_t toIndex( Enum value ) noexcept {
        return static_cast<size_t>( value );
    }

    struct StateEventHash {
        size_t operator()( const std::pair<size_t, size_t>& key ) const noexcept {
            return key.first ^ ( key.second + 0x9e3779b9 + ( key.first << 6 ) + ( key.first >> 2 ) );
        }
    };
}  // namespace detail

template <typename StateEnum,
          typename EventEnum,
          typename EventContext     = EmptyContext,
          size_t StateCapacity      = 32,
          size_t TransitionCapacity = 128>
struct Fsm {
    using Guard          = std::function<bool( const EventContext& )>;
    using Action         = std::function<void( const EventContext& )>;
    using StateCallback  = std::function<void()>;
    using InternalAction = std::function<void( const EventContext& )>;
    using UnknownHandler = std::function<void( StateEnum from, EventEnum event, const EventContext& )>;

    using EnumToString = std::function<std::string( int )>;
    using Logger       = std::function<void( const std::string& )>;

    explicit Fsm( StateEnum initial_state, size_t max_queue_size = 100 )
        : _current_state( initial_state )
        , _started( false )
        , _fatal_error( false )
        , _max_queue_size( max_queue_size ) {
        _enter_map.reserve( StateCapacity );
        _exit_map.reserve( StateCapacity );
        _internal_map.reserve( StateCapacity );
        _transition_map.reserve( TransitionCapacity );
        _global_transition_map.reserve( StateCapacity );
    }

    Fsm( const Fsm& )            = delete;
    Fsm& operator=( const Fsm& ) = delete;

    void onEnter( StateEnum state, StateCallback callback ) {
        _enter_map[ detail::toIndex( state ) ] = std::move( callback );
    }

    void onExit( StateEnum state, StateCallback callback ) {
        _exit_map[ detail::toIndex( state ) ] = std::move( callback );
    }

    void onInternal( StateEnum state, EventEnum event, InternalAction action ) {
        const auto key       = std::make_pair( detail::toIndex( state ), detail::toIndex( event ) );
        _internal_map[ key ] = std::move( action );
    }

    void onTransition( StateEnum from, EventEnum event, StateEnum to, Guard guard = {}, Action action = {} ) {
        const auto key = std::make_pair( detail::toIndex( from ), detail::toIndex( event ) );
        _transition_map[ key ].push_back( TransitionRule{ to, std::move( guard ), std::move( action ) } );
    }

    void onGlobalTransition( EventEnum event, StateEnum to, Guard guard = {}, Action action = {} ) {
        _global_transition_map[ detail::toIndex( event ) ].push_back( TransitionRule{ to, std::move( guard ), std::move( action ) } );
    }

    void onUnknownTransition( UnknownHandler handler ) {
        _unknown_handler = std::move( handler );
    }

    void setLogger( Logger logger, EnumToString state_to_str = nullptr, EnumToString event_to_str = nullptr ) {
        _logger       = std::move( logger );
        _state_to_str = std::move( state_to_str );
        _event_to_str = std::move( event_to_str );
    }

    void start() {
        if ( _started.load( std::memory_order_acquire ) || _fatal_error.load( std::memory_order_acquire ) ) return;
        _started.store( true, std::memory_order_release );
        log( "[FSM] Started. Initial State: " + stateToStr( _current_state.load( std::memory_order_relaxed ) ) );
        callEnter( _current_state.load( std::memory_order_relaxed ) );
    }

    // 【修复1：彻底解决 reset 与 dispatchEvents 之间的并发竞态，利用自旋等待确保事务安全退出】
    void reset( StateEnum safe_state ) {
        // 1. 挂起免打扰牌，迫使当前或将来的 dispatch 退出/拒绝服务
        _fatal_error.store( true, std::memory_order_release );

        // 2. 自旋等待当前正在执行的 dispatch 事件退出
        while ( _is_dispatching.load( std::memory_order_acquire ) ) {
            std::this_thread::yield();
        }

        // 3. 此时已经绝对安全，开始清理并重置状态
        std::lock_guard<std::mutex> lock( _queue_mutex );
        std::queue<EventData>       empty;
        std::swap( _event_queue, empty );

        _current_state.store( safe_state, std::memory_order_release );
        _fatal_error.store( false, std::memory_order_release );
        _started.store( false, std::memory_order_release );
        log( "[FSM] Reset triggered. Safe State: " + stateToStr( safe_state ) );
    }

    void postEvent( EventEnum event, const EventContext& ctx = EventContext{} ) {
        if ( _fatal_error.load( std::memory_order_relaxed ) ) {
            log( "[FSM WARNING] Fsm is FATAL or Resetting. Ignored event: " + eventToStr( event ) );
            return;
        }

        std::lock_guard<std::mutex> lock( _queue_mutex );
        if ( _event_queue.size() >= _max_queue_size ) {
            log( "[FSM WARNING] Event queue full! Dropping oldest event." );
            _event_queue.pop();
        }
        _event_queue.push( { event, ctx } );
    }

    void dispatchEvents() {
        if ( _fatal_error.load( std::memory_order_relaxed ) ) return;
        if ( _is_dispatching.exchange( true, std::memory_order_acquire ) ) return;

        struct DispatchGuard {
            std::atomic<bool>& flag;
            ~DispatchGuard() { flag.store( false, std::memory_order_release ); }
        } guard{ _is_dispatching };

        while ( true ) {
            // 如果外部调用了 reset() 置高了 fatal_error，优雅且迅速地中断消费循环
            if ( _fatal_error.load( std::memory_order_acquire ) ) break;

            EventData e;
            {
                std::lock_guard<std::mutex> lock( _queue_mutex );
                if ( _event_queue.empty() ) break;
                e = std::move( _event_queue.front() );
                _event_queue.pop();
            }
            processEventInternal( e.event, e.ctx );
        }
    }

    StateEnum currentState() const noexcept { return _current_state.load( std::memory_order_acquire ); }
    bool      isFatal() const noexcept { return _fatal_error.load( std::memory_order_acquire ); }

private:
    struct TransitionRule {
        StateEnum _to;
        Guard     _guard;
        Action    _action;
    };

    struct EventData {
        EventEnum    event;
        EventContext ctx;
    };

    FsmResult processEventInternal( EventEnum event, const EventContext& ctx ) {
        // 【修复2：统一视图。将 load() 缓存到局部变量，解决由于竞态带来的日志与逻辑状态不一致问题】
        const auto current_s = _current_state.load( std::memory_order_relaxed );
        const auto state_idx = detail::toIndex( current_s );
        const auto event_idx = detail::toIndex( event );
        const auto key       = std::make_pair( state_idx, event_idx );

        log( "[FSM] Processing Event: " + eventToStr( event ) + " in State: " + stateToStr( current_s ) );
        bool guard_rejected = false;

        const auto global_it = _global_transition_map.find( event_idx );
        if ( global_it != _global_transition_map.end() ) {
            if ( executeTransition( global_it->second, ctx, event ) ) return FsmResult::Handled;
            guard_rejected = true;
        }

        const auto transition_it = _transition_map.find( key );
        if ( transition_it != _transition_map.end() ) {
            if ( executeTransition( transition_it->second, ctx, event ) ) return FsmResult::Handled;
            guard_rejected = true;
        }

        const auto internal_it = _internal_map.find( key );
        if ( internal_it != _internal_map.end() && internal_it->second ) {
            internal_it->second( ctx );
            log( "[FSM] Triggered Internal Action." );
            return FsmResult::Handled;
        }

        if ( _unknown_handler && !guard_rejected ) {
            log( "[FSM] Unknown Event." );
            _unknown_handler( current_s, event, ctx );
            return FsmResult::Unknown;
        }

        log( guard_rejected ? "[FSM] Event Guard Rejected." : "[FSM] Event Ignored." );
        return guard_rejected ? FsmResult::GuardRejected : FsmResult::Ignored;
    }

    bool executeTransition( const std::vector<TransitionRule>& rules, const EventContext& ctx, EventEnum event ) {
        for ( const auto& rule : rules ) {
            if ( rule._guard && !rule._guard( ctx ) ) continue;

            StateEnum old_state = _current_state.load( std::memory_order_relaxed );

            try {
                callExit( old_state );
                if ( rule._action ) rule._action( ctx );

                _current_state.store( rule._to, std::memory_order_release );
                log( "[FSM] Transition: " + stateToStr( old_state ) + " -(" + eventToStr( event ) + ")-> " + stateToStr( rule._to ) );

                callEnter( rule._to );
                return true;
            }
            catch ( const std::exception& e ) {
                _current_state.store( old_state, std::memory_order_release );
                _fatal_error.store( true, std::memory_order_release );

                log( std::string( "[FSM FATAL ERROR] Exception during transition: " ) + e.what() + ". State rolled back to: " + stateToStr( old_state ) );
                throw;
            }
            catch ( ... ) {
                _current_state.store( old_state, std::memory_order_release );
                _fatal_error.store( true, std::memory_order_release );

                log( "[FSM FATAL ERROR] Unknown exception during transition! State rolled back." );
                throw;
            }
        }
        return false;
    }

    void callEnter( StateEnum state ) {
        const auto it = _enter_map.find( detail::toIndex( state ) );
        if ( it != _enter_map.end() && it->second ) {
            it->second();
        }
    }

    void callExit( StateEnum state ) {
        const auto it = _exit_map.find( detail::toIndex( state ) );
        if ( it != _exit_map.end() && it->second ) {
            it->second();
        }
    }

    std::string stateToStr( StateEnum s ) const { return _state_to_str ? _state_to_str( detail::toIndex( s ) ) : std::to_string( detail::toIndex( s ) ); }
    std::string eventToStr( EventEnum e ) const { return _event_to_str ? _event_to_str( detail::toIndex( e ) ) : std::to_string( detail::toIndex( e ) ); }
    void        log( const std::string& msg ) const {
               if ( _logger ) _logger( msg );
    }

    std::atomic<StateEnum> _current_state;
    std::atomic<bool>      _started;
    std::atomic<bool>      _fatal_error;

    using StateTable            = std::unordered_map<size_t, StateCallback>;
    using InternalTable         = std::unordered_map<std::pair<size_t, size_t>, InternalAction, detail::StateEventHash>;
    using TransitionTable       = std::unordered_map<std::pair<size_t, size_t>, std::vector<TransitionRule>, detail::StateEventHash>;
    using GlobalTransitionTable = std::unordered_map<size_t, std::vector<TransitionRule>>;

    StateTable            _enter_map;
    StateTable            _exit_map;
    InternalTable         _internal_map;
    TransitionTable       _transition_map;
    GlobalTransitionTable _global_transition_map;
    UnknownHandler        _unknown_handler;

    size_t                _max_queue_size;
    std::mutex            _queue_mutex;
    std::queue<EventData> _event_queue;
    std::atomic<bool>     _is_dispatching{ false };

    Logger       _logger;
    EnumToString _state_to_str;
    EnumToString _event_to_str;
};

}  // namespace fsm

UTILS_NS_END

#endif /* UTILS_FSM_FSM_H */