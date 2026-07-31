#ifndef UTILS_FSM_FSM_H
#define UTILS_FSM_FSM_H

#include <atomic>
#include <cassert>
#include <cstddef>
#include <functional>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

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
}  // namespace detail

template <typename StateEnum,
          typename EventEnum,
          typename EventContext = EmptyContext,
          size_t StateCapacity  = 32,
          size_t EventCapacity  = 128>
struct Fsm {
    using Guard          = std::function<bool( const EventContext& )>;
    using Action         = std::function<void( const EventContext& )>;
    using UnknownHandler = std::function<void( StateEnum from, EventEnum event, const EventContext& )>;
    using EnumToString   = std::function<std::string( int )>;
    using Logger         = std::function<void( const std::string& )>;

    // ──────────────────────── 构造 / 生命周期 ────────────────────────
    explicit Fsm( StateEnum initial_state, size_t max_queue_size = 100 )
        : _state( initial_state )
        , _max_queue( max_queue_size ) {}

    Fsm( const Fsm& )            = delete;
    Fsm& operator=( const Fsm& ) = delete;

    // ──────────────────────── 规则注册 API ────────────────────────

    /// 绑定一个状态转移：from + event → to
    /// 若 from == to 则为"自转移"（内部动作），状态不变但 action 触发
    /// guard 返回 false 时跳过本条规则，继续尝试同组下一条
    Fsm& bind( StateEnum from, EventEnum event, StateEnum to, Guard guard = {}, Action action = {} ) {
        auto si = detail::toIndex( from );
        auto ei = detail::toIndex( event );
        if ( si >= StateCapacity )
            throw std::out_of_range( "[FSM] State index " + std::to_string( si ) + " >= capacity " + std::to_string( StateCapacity ) );
        if ( ei >= EventCapacity )
            throw std::out_of_range( "[FSM] Event index " + std::to_string( ei ) + " >= capacity " + std::to_string( EventCapacity ) );
        _table[ si ][ ei ].push_back( Rule{ to, std::move( guard ), std::move( action ) } );
        return *this;
    }

    /// 绑定全局转移：任意状态下收到 event → to（优先级高于状态转移）
    Fsm& bindGlobal( EventEnum event, StateEnum to, Guard guard = {}, Action action = {} ) {
        auto ei = detail::toIndex( event );
        if ( ei >= EventCapacity )
            throw std::out_of_range( "[FSM] Event index " + std::to_string( ei ) + " >= capacity " + std::to_string( EventCapacity ) );
        _global[ ei ].push_back( Rule{ to, std::move( guard ), std::move( action ) } );
        return *this;
    }

    // ──────────────────────── 状态级回调 API ────────────────────────

    /// 注册状态进入回调：无论从哪条边迁入，onEnter 总会触发一次
    /// 对于自转移（from == to），不调用 onEnter/onExit
    Fsm& onEnter( StateEnum state, std::function<void()> action ) {
        auto si = detail::toIndex( state );
        if ( si >= StateCapacity )
            throw std::out_of_range( "[FSM] State index " + std::to_string( si ) + " >= capacity " + std::to_string( StateCapacity ) );
        _onEnter[ si ] = std::move( action );
        return *this;
    }

    /// 注册状态退出回调：无论从哪条边迁出，onExit 总会触发一次
    /// 对于自转移（from == to），不调用 onEnter/onExit
    Fsm& onExit( StateEnum state, std::function<void()> action ) {
        auto si = detail::toIndex( state );
        if ( si >= StateCapacity )
            throw std::out_of_range( "[FSM] State index " + std::to_string( si ) + " >= capacity " + std::to_string( StateCapacity ) );
        _onExit[ si ] = std::move( action );
        return *this;
    }

    /// 注册"未知转移"处理器（所有未 bind 的 (state, event) 触发）
    Fsm& onUnknown( UnknownHandler handler ) {
        _unknown = std::move( handler );
        return *this;
    }

    // ──────────────────────── 日志 ────────────────────────
    Fsm& setLogger( Logger logger, EnumToString s2s = nullptr, EnumToString e2s = nullptr ) {
        _logger = std::move( logger );
        _s2s    = std::move( s2s );
        _e2s    = std::move( e2s );
        return *this;
    }

    // ──────────────────────── 运行时 API ────────────────────────
    void start() {
        if ( _started.load( std::memory_order_acquire ) || _fatal.load( std::memory_order_acquire ) ) return;
        _started.store( true, std::memory_order_release );
        log( "[FSM] Started. Initial: " + stateStr( _state.load() ) );
    }

    void reset( StateEnum safe_state ) {
        _fatal.store( true, std::memory_order_release );

        while ( _dispatching.load( std::memory_order_acquire ) ) {
            std::this_thread::yield();
        }

        {
            std::lock_guard<std::mutex> lock( _q_mtx );
            std::queue<EventData>       empty;
            std::swap( _q, empty );
        }

        _state.store( safe_state, std::memory_order_release );
        _fatal.store( false, std::memory_order_release );
        _started.store( false, std::memory_order_release );
        log( "[FSM] Reset → " + stateStr( safe_state ) );
    }

    void postEvent( EventEnum event, const EventContext& ctx = {} ) {
        if ( _fatal.load( std::memory_order_relaxed ) ) {
            log( "[FSM WARN] Fatal — event dropped: " + eventStr( event ) );
            return;
        }

        std::lock_guard<std::mutex> lock( _q_mtx );
        if ( _q.size() >= _max_queue ) {
            log( "[FSM WARN] Queue full — dropping oldest" );
            _q.pop();
        }
        _q.push( { event, ctx } );
    }

    void dispatchEvents() {
        if ( _fatal.load( std::memory_order_relaxed ) ) return;
        if ( _dispatching.exchange( true, std::memory_order_acquire ) ) return;

        struct Guard {
            std::atomic<bool>& f;
            ~Guard() { f.store( false, std::memory_order_release ); }
        } guard{ _dispatching };

        while ( true ) {
            if ( _fatal.load( std::memory_order_acquire ) ) break;

            EventData e;
            {
                std::lock_guard<std::mutex> lock( _q_mtx );
                if ( _q.empty() ) break;
                e = std::move( _q.front() );
                _q.pop();
            }
            process( e.event, e.ctx );
        }
    }

    StateEnum currentState() const noexcept { return _state.load( std::memory_order_acquire ); }
    bool      isFatal() const noexcept { return _fatal.load( std::memory_order_acquire ); }

private:
    struct Rule {
        StateEnum to;
        Guard     guard;
        Action    action;
    };
    struct EventData {
        EventEnum    event;
        EventContext ctx;
    };

    // ──────── 事件处理 ────────
    FsmResult process( EventEnum event, const EventContext& ctx ) {
        auto si       = detail::toIndex( _state.load( std::memory_order_relaxed ) );
        auto ei       = detail::toIndex( event );
        bool g_reject = false;

        // 热路径 debug 断言：状态/事件枚举值不应超容
        assert( si < StateCapacity && "State index out of range" );
        assert( ei < EventCapacity && "Event index out of range" );

        log( "[FSM] Event: " + eventStr( event ) + " @ " + stateStr( _state.load() ) );

        // 1) 全局规则（优先级最高）
        if ( tryRules( _global[ ei ], ctx, event, g_reject ) ) return FsmResult::Handled;

        // 2) 状态规则
        if ( tryRules( _table[ si ][ ei ], ctx, event, g_reject ) ) return FsmResult::Handled;

        // 3) Unknown handler
        if ( _unknown && !g_reject ) {
            _unknown( _state.load(), event, ctx );
            log( "[FSM] Unknown event → handler" );
            return FsmResult::Unknown;
        }

        log( g_reject ? "[FSM] Guard rejected" : "[FSM] Ignored" );
        return g_reject ? FsmResult::GuardRejected : FsmResult::Ignored;
    }

    bool tryRules( const std::vector<Rule>& rules, const EventContext& ctx, EventEnum event, bool& g_reject ) {
        for ( const auto& r : rules ) {
            if ( r.guard && !r.guard( ctx ) ) {
                g_reject = true;
                continue;
            }
            execute( r, ctx, event );
            return true;
        }
        return false;
    }

    void execute( const Rule& r, const EventContext& ctx, EventEnum event ) {
        StateEnum old        = _state.load( std::memory_order_relaxed );
        bool      self_trans = ( old == r.to );
        try {
            // 自转移：仅执行 action，不触发 onEnter/onExit
            if ( !self_trans && _onExit[ detail::toIndex( old ) ] )
                _onExit[ detail::toIndex( old ) ]();

            if ( r.action ) r.action( ctx );

            if ( !self_trans && _onEnter[ detail::toIndex( r.to ) ] )
                _onEnter[ detail::toIndex( r.to ) ]();

            _state.store( r.to, std::memory_order_release );
            log( "[FSM] " + stateStr( old ) + " —(" + eventStr( event ) + ")—> " + stateStr( r.to ) );
        }
        catch ( const std::exception& e ) {
            // _state 尚未被修改（store 在 try 块最末），不需要回滚写入。
            // 但物理副作用（onExit 已执行）不可逆，因此必须 Fatal 锁定。
            _fatal.store( true, std::memory_order_release );
            log( std::string( "[FSM FATAL] " ) + e.what() + " | state remains " + stateStr( old ) );
            throw;
        }
        catch ( ... ) {
            _fatal.store( true, std::memory_order_release );
            log( "[FSM FATAL] Unknown exception | state remains " + stateStr( old ) );
            throw;
        }
    }

    // ──────── 日志辅助 ────────
    std::string stateStr( StateEnum s ) const {
        return _s2s ? _s2s( detail::toIndex( s ) ) : std::to_string( detail::toIndex( s ) );
    }
    std::string eventStr( EventEnum e ) const {
        return _e2s ? _e2s( detail::toIndex( e ) ) : std::to_string( detail::toIndex( e ) );
    }
    void log( const std::string& msg ) const {
        if ( _logger ) _logger( msg );
    }

    // ──────── 数据成员 ────────
    std::vector<Rule>     _table[ StateCapacity ][ EventCapacity ];  // 状态 × 事件 → 规则列表
    std::vector<Rule>     _global[ EventCapacity ];                  // 全局事件 → 规则列表
    std::function<void()> _onEnter[ StateCapacity ];                 // 每状态的进入回调
    std::function<void()> _onExit[ StateCapacity ];                  // 每状态的退出回调
    UnknownHandler        _unknown;

    std::atomic<StateEnum> _state;
    std::atomic<bool>      _started{ false };
    std::atomic<bool>      _fatal{ false };
    std::atomic<bool>      _dispatching{ false };

    size_t                _max_queue;
    std::mutex            _q_mtx;
    std::queue<EventData> _q;

    Logger       _logger;
    EnumToString _s2s;
    EnumToString _e2s;
};

}  // namespace fsm

#endif /* UTILS_FSM_FSM_H */
