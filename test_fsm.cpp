#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "fsm.h"

// ─────────────── 测试框架微件 ───────────────
static int  _total_checks = 0;
static int  _test_checks  = 0;
static int  _fails        = 0;
static bool _test_failed  = false;

#define CHECK( cond )                                                \
    do {                                                             \
        ++_test_checks;                                              \
        if ( !( cond ) ) {                                           \
            _test_failed = true;                                     \
            ++_fails;                                                \
            fprintf( stderr, "  FAIL (%d): %s\n", __LINE__, #cond ); \
        }                                                            \
    } while ( 0 )

#define END_TEST()                                            \
    do {                                                      \
        _total_checks += _test_checks;                        \
        if ( _test_failed )                                   \
            printf( "(%d checks) FAILED\n\n", _test_checks ); \
        else                                                  \
            printf( "(%d checks) OK\n\n", _test_checks );     \
        _test_checks = 0;                                     \
        _test_failed = false;                                 \
    } while ( 0 )

#define TEST( title )         \
    printf( "[" title "] " ); \
    fflush( stdout )

// ─────────────── 公共枚举 ───────────────
enum class State : int { Idle = 0,
                         Running,
                         Paused,
                         Error };
enum class Event : int { Start = 0,
                         Stop,
                         Pause,
                         Resume,
                         Tick,
                         Fault,
                         Reset,
                         UnknownEvent };

const char* state_name( int s ) {
    switch ( ( State )s ) {
    case State::Idle: return "Idle";
    case State::Running: return "Running";
    case State::Paused: return "Paused";
    case State::Error: return "Error";
    default: return "?";
    }
}
const char* event_name( int e ) {
    switch ( ( Event )e ) {
    case Event::Start: return "Start";
    case Event::Stop: return "Stop";
    case Event::Pause: return "Pause";
    case Event::Resume: return "Resume";
    case Event::Tick: return "Tick";
    case Event::Fault: return "Fault";
    case Event::Reset: return "Reset";
    case Event::UnknownEvent: return "Unknown";
    default: return "?";
    }
}

struct Ctx {
    int value = 0;
};

// ============================================================
// Test  1: Basic Transitions
// ============================================================
void test_basic_bind_transitions() {
    TEST( "Basic Bind Transitions" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );

    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.bind( State::Running, Event::Pause, State::Paused );
    fsm.bind( State::Paused, Event::Resume, State::Running );
    fsm.bind( State::Running, Event::Stop, State::Idle );

    fsm.start();

    // Idle → Running
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );

    // Running → Paused
    fsm.postEvent( Event::Pause );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Paused );

    // Paused → Running
    fsm.postEvent( Event::Resume );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );

    // Running → Idle
    fsm.postEvent( Event::Stop );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Idle );

    // No rule for Idle + Stop → 应忽略
    fsm.postEvent( Event::Stop );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Idle );

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test  2: Guard Conditions
// ============================================================
void test_guard_conditions() {
    TEST( "Guard Conditions" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );

    // 两条规则同 (Idle, Start)，不同 guard
    fsm.bind( State::Idle, Event::Start, State::Running, []( const Ctx& c ) { return c.value > 5; } );
    fsm.bind( State::Idle, Event::Start, State::Paused, []( const Ctx& c ) { return c.value > 0 && c.value <= 5; } );
    // 无 guard 规则兜底
    fsm.bind( State::Idle, Event::Start, State::Error );

    fsm.start();

    {  // value=10 → 第一条命中 → Running
        fsm.postEvent( Event::Start, Ctx{ 10 } );
        fsm.dispatchEvents();
        CHECK( fsm.currentState() == State::Running );
        fsm.reset( State::Idle );
        fsm.start();
    }
    {  // value=3 → 第二条命中 → Paused
        fsm.postEvent( Event::Start, Ctx{ 3 } );
        fsm.dispatchEvents();
        CHECK( fsm.currentState() == State::Paused );
        fsm.reset( State::Idle );
        fsm.start();
    }
    {  // value=0 → 前两条 guard 失败 → 兜底 → Error
        fsm.postEvent( Event::Start, Ctx{ 0 } );
        fsm.dispatchEvents();
        CHECK( fsm.currentState() == State::Error );
        fsm.reset( State::Idle );
        fsm.start();
    }

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test  3: Internal / Idempotent Actions (from == to)
// ============================================================
void test_internal_actions() {
    TEST( "Internal / Idempotent Actions" );

    int counter = 0;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running );
    // from == to → 状态不变，action 触发
    fsm.bind( State::Running, Event::Tick, State::Running, {}, [ & ]( const Ctx& ) { ++counter; } );

    fsm.start();
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );
    CHECK( counter == 0 );

    // 多次 Tick
    for ( int i = 0; i < 5; ++i ) {
        fsm.postEvent( Event::Tick );
    }
    fsm.dispatchEvents();
    CHECK( counter == 5 );
    CHECK( fsm.currentState() == State::Running );  // 状态不变

    // 额外 dispatch 一次，队列空，counter 不变
    fsm.dispatchEvents();
    CHECK( counter == 5 );

    END_TEST();
}

// ============================================================
// Test  4: Global Transition Priority
// ============================================================
void test_global_priority() {
    TEST( "Global Transition Priority" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running );

    // 跨越所有状态的 Fault → Error（优先级 > 状态规则）
    fsm.bindGlobal( Event::Fault, State::Error );

    // 同时注册一个状态级 Fault 规则（只有 global guard 失败时触发）
    fsm.bind( State::Running, Event::Fault, State::Idle, []( const Ctx& c ) { return c.value == 42; } );

    fsm.start();
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );

    // 1) Global Fault 无 guard → 直接到 Error
    fsm.postEvent( Event::Fault, Ctx{ 99 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Error );

    // 2) 在 Idle 收到 Fault，global 也生效
    fsm.reset( State::Idle );
    fsm.start();
    fsm.postEvent( Event::Fault );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Error );
    CHECK( !fsm.isFatal() );

    // 3) 两个 global Fault 规则 + guard 竞争
    {
        fsm::Fsm<State, Event, Ctx, 8, 16> fsm2( State::Idle );
        fsm2.bindGlobal( Event::Fault, State::Error, []( const Ctx& c ) { return c.value > 10; } );
        fsm2.bindGlobal( Event::Fault, State::Paused, []( const Ctx& c ) { return c.value <= 10; } );
        fsm2.start();
        fsm2.postEvent( Event::Fault, Ctx{ 50 } );
        fsm2.dispatchEvents();
        CHECK( fsm2.currentState() == State::Error );
    }

    END_TEST();
}

// ============================================================
// Test  5: Unknown Transition Handler
// ============================================================
void test_unknown_handler() {
    TEST( "Unknown Transition Handler" );

    int   unknown_count = 0;
    State last_state    = State::Idle;
    Event last_event    = Event::Start;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.onUnknown( [ & ]( State s, Event e, const Ctx& ) {
        ++unknown_count;
        last_state = s;
        last_event = e;
    } );
    fsm.start();

    // Start → 有规则，不触发 unknown
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( unknown_count == 0 );

    // Stop @ Running → 无规则，触发 unknown
    fsm.postEvent( Event::Stop );
    fsm.dispatchEvents();
    CHECK( unknown_count == 1 );
    CHECK( last_state == State::Running );
    CHECK( last_event == Event::Stop );
    CHECK( fsm.currentState() == State::Running );  // 状态不变

    END_TEST();
}

// ============================================================
// Test  6: Self-Transition (bind from==to, action fires)
// ============================================================
void test_self_transition() {
    TEST( "Self-Transition (bind from==to)" );

    int action_count = 0;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Tick, State::Idle, {}, [ & ]( const Ctx& ) { ++action_count; } );
    fsm.start();

    CHECK( fsm.currentState() == State::Idle );
    CHECK( action_count == 0 );

    // self-transition: Tick while Idle
    fsm.postEvent( Event::Tick );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Idle );  // 状态未变
    CHECK( action_count == 1 );

    fsm.postEvent( Event::Tick, Ctx{ 42 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Idle );
    CHECK( action_count == 2 );

    // 两次连续 Tick
    fsm.postEvent( Event::Tick );
    fsm.postEvent( Event::Tick );
    fsm.dispatchEvents();
    CHECK( action_count == 4 );
    CHECK( fsm.currentState() == State::Idle );

    END_TEST();
}

// ============================================================
// Test  7: Exception Safety & State Rollback
// ============================================================
void test_exception_safety() {
    TEST( "Exception Safety & State Rollback" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );

    fsm.bind( State::Idle, Event::Start, State::Running );
    // 这条规则转移到 Error，但 action 抛异常
    fsm.bind( State::Running, Event::Fault, State::Error, {}, []( const Ctx& ) { throw std::runtime_error( "sensor fault" ); } );

    fsm.start();
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );
    CHECK( !fsm.isFatal() );

    // 触发 Fault → action 抛异常 → 回滚到 Running → Fatal
    bool exception_caught = false;
    try {
        fsm.postEvent( Event::Fault );
        fsm.dispatchEvents();
    }
    catch ( const std::runtime_error& ) {
        exception_caught = true;
    }
    catch ( ... ) {
    }

    CHECK( exception_caught );
    CHECK( fsm.currentState() == State::Running );  // 回滚
    CHECK( fsm.isFatal() );                         // 进入 fatal

    END_TEST();
}

// ============================================================
// Test  8: Fatal = No Further Events Processed
// ============================================================
void test_fatal_blocks_events() {
    TEST( "Fatal Blocks Further Events" );

    int action_count = 0;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running, {}, [ & ]( const Ctx& ) { ++action_count; throw std::runtime_error( "oops" ); } );
    fsm.bind( State::Idle, Event::Tick, State::Idle, {}, [ & ]( const Ctx& ) { ++action_count; } );

    fsm.start();

    // Start throws → fatal
    try {
        fsm.postEvent( Event::Start );
        fsm.dispatchEvents();
    }
    catch ( ... ) {
    }
    CHECK( fsm.isFatal() );
    CHECK( action_count == 1 );  // Start 的 action 确实执行了

    // 后续事件全部被忽略
    fsm.postEvent( Event::Tick );
    fsm.dispatchEvents();
    CHECK( action_count == 1 );                  // Tick action 未触发
    CHECK( fsm.currentState() == State::Idle );  // 保持

    END_TEST();
}

// ============================================================
// Test  9: Multi-threaded postEvent
// ============================================================
void test_multithreaded_post() {
    TEST( "Multi-threaded postEvent" );

    constexpr int N_THREADS    = 4;
    constexpr int N_PER_THREAD = 2500;
    constexpr int TOTAL        = N_THREADS * N_PER_THREAD;

    std::atomic<int> counter{ 0 };

    // 队列足够大
    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle, TOTAL * 2 );

    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.bind( State::Running, Event::Tick, State::Running, {}, [ & ]( const Ctx& ) { counter.fetch_add( 1 ); } );
    fsm.bind( State::Running, Event::Stop, State::Idle );

    fsm.start();
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );

    // 4 线程并发 postEvent(Tick)
    std::vector<std::thread> threads;
    for ( int i = 0; i < N_THREADS; ++i )
        threads.emplace_back( [ & ] {
            for ( int j = 0; j < N_PER_THREAD; ++j )
                fsm.postEvent( Event::Tick );
        } );
    for ( auto& t : threads )
        t.join();

    // dispatch 全部消费
    int dispatched = 0;
    while ( dispatched < TOTAL ) {
        fsm.dispatchEvents();
        dispatched = counter.load();
        if ( dispatched >= TOTAL ) break;
    }
    CHECK( counter.load() == TOTAL );
    CHECK( fsm.currentState() == State::Running );
    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 10: Queue Overflow → Drop Oldest
// ============================================================
void test_queue_overflow() {
    TEST( "Queue Overflow → Drop Oldest" );

    constexpr size_t QSIZE = 8;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle, QSIZE );
    int                                counter = 0;
    fsm.bind( State::Idle, Event::Tick, State::Idle, {}, [ & ]( const Ctx& c ) { counter += c.value; } );

    fsm.start();

    // push 20 events → only last 8 survive
    for ( int i = 0; i < 20; ++i )
        fsm.postEvent( Event::Tick, Ctx{ 1 } );

    fsm.dispatchEvents();
    // 只处理了最后 8 个
    CHECK( counter == ( int )QSIZE );
    CHECK( counter < 20 );
    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 11: Robot Joint E2E（业务全部在 Robot 回调里）
// ============================================================
void test_robot_joint_e2e() {
    TEST( "Robot Joint E2E" );

    enum class JState : int { Disabled = 0,
                              Idle,
                              Moving,
                              Holding,
                              Error };
    enum class JEvent : int { PowerOn = 0,
                              MoveTo,
                              PosReached,
                              Tick,
                              Fault,
                              Reset };
    struct JCtx {
        double pos = 0;
        double vel = 0;
        bool   pwr = false;
        int    flt = 0;
    };

    // —— "Robot 类" —— 所有业务在回调里，FSM 只管状态
    struct {
        double pos  = 0;
        bool   on   = false;
        int    tcnt = 0;
        int    ecnt = 0;
        void   powerOn( const JCtx& c ) { on = c.pwr; }
        void   startMove( const JCtx& c ) {
              pos  = c.pos;
              tcnt = 0;
        }
        void tickMove( const JCtx& c ) {
            pos += c.vel * 0.001;
            ++tcnt;
        }
        void posHold( const JCtx& ) { /* arrived */
        }
        void onFault( const JCtx& c ) { ecnt = c.flt; }
        void onFaultReset( const JCtx& ) { on = false; }
    } robot;

    fsm::Fsm<JState, JEvent, JCtx, 8, 16> fsm( JState::Disabled, /*queue*/ 10000 );
    fsm
        .bind(
            JState::Disabled, JEvent::PowerOn, JState::Idle, []( const JCtx& c ) { return c.pwr; }, [ & ]( const JCtx& c ) { robot.powerOn( c ); } )
        .bind( JState::Idle, JEvent::MoveTo, JState::Moving, {}, [ & ]( const JCtx& c ) { robot.startMove( c ); } )
        .bind( JState::Moving, JEvent::Tick, JState::Moving, {}, [ & ]( const JCtx& c ) { robot.tickMove( c ); } )
        .bind(
            JState::Moving, JEvent::PosReached, JState::Holding, [ & ]( const JCtx& ) { return robot.pos >= 1.0; }, [ & ]( const JCtx& c ) { robot.posHold( c ); } )
        .bindGlobal( JEvent::Fault, JState::Error, {}, [ & ]( const JCtx& c ) { robot.onFault( c ); } )
        .bind( JState::Error, JEvent::Reset, JState::Disabled, {}, [ & ]( const JCtx& c ) { robot.onFaultReset( c ); } );

    fsm.start();

    // PowerOn → Idle
    fsm.postEvent( JEvent::PowerOn, JCtx{ .pwr = true } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Idle );
    CHECK( robot.on );

    // MoveTo → Moving
    fsm.postEvent( JEvent::MoveTo, JCtx{ .pos = 0.0, .vel = 0.2 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Moving );
    CHECK( robot.pos == 0.0 );

    // 6 Tick → 位置推进
    for ( int i = 0; i < 6; ++i )
        fsm.postEvent( JEvent::Tick, JCtx{ .pos = robot.pos, .vel = 0.2 } );
    fsm.dispatchEvents();
    // pos ≈ 0 + 6 * 0.0002 = 0.0012 → 还未到 1.0
    CHECK( robot.tcnt == 6 );
    CHECK( fsm.currentState() == JState::Moving );

    // PosReached guard 要求 pos >= 1.0 → 先用大量 Tick 推进
    for ( int i = 0; i < 5000; ++i )
        fsm.postEvent( JEvent::Tick, JCtx{ .pos = robot.pos, .vel = 0.2 } );
    fsm.dispatchEvents();
    CHECK( robot.pos >= 1.0 );

    // 现在 PosReached guard 应通过
    fsm.postEvent( JEvent::PosReached, JCtx{ .pos = robot.pos } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Holding );

    // Fault 全局 → Error
    fsm.postEvent( JEvent::Fault, JCtx{ .flt = 99 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Error );
    CHECK( robot.ecnt == 99 );

    // Reset → Disabled
    fsm.postEvent( JEvent::Reset );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Disabled );
    CHECK( !robot.on );

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 12: Post-exception State Read Consistency
// ============================================================
void test_post_exception_consistency() {
    TEST( "Post-Exception State Consistency" );

    int step = 0;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running, {}, [ & ]( const Ctx& ) { step = 1; } );
    fsm.bind( State::Running, Event::Tick, State::Running, {}, [ & ]( const Ctx& ) { step = 2; throw std::logic_error( "tick fail" ); } );

    fsm.start();
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( step == 1 );
    CHECK( fsm.currentState() == State::Running );

    // Tick throws
    try {
        fsm.postEvent( Event::Tick );
        fsm.dispatchEvents();
    }
    catch ( ... ) {
    }
    CHECK( step == 2 );                             // action 执行了
    CHECK( fsm.currentState() == State::Running );  // 回滚
    CHECK( fsm.isFatal() );

    // postEvent 应被 fatal 拦截
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );  // 没有变化

    END_TEST();
}

// ============================================================
// Test 13: Reset Recovery
// ============================================================
void test_reset_recovery() {
    TEST( "Reset Recovery" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running, {}, []( const Ctx& ) { throw std::runtime_error( "broken" ); } );
    fsm.start();

    try {
        fsm.postEvent( Event::Start );
        fsm.dispatchEvents();
    }
    catch ( ... ) {
    }
    CHECK( fsm.isFatal() );

    // reset → 恢复到 Idle，fatal 清除
    fsm.reset( State::Idle );
    CHECK( !fsm.isFatal() );
    CHECK( fsm.currentState() == State::Idle );

    // 可重新 start 使用
    fsm.start();
    CHECK( fsm.currentState() == State::Idle );
    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 14: Empty Dispatch is Safe
// ============================================================
void test_empty_dispatch() {
    TEST( "Empty Dispatch is Safe" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.start();

    // 连续空 dispatch
    for ( int i = 0; i < 10; ++i )
        fsm.dispatchEvents();

    CHECK( fsm.currentState() == State::Idle );
    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 15: Guard Fallthrough → GuardRejected
// ============================================================
void test_guard_fallthrough() {
    TEST( "Guard Fallthrough → All Rejected" );

    int action_count = 0;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.bind(
        State::Idle, Event::Start, State::Running, []( const Ctx& c ) { return c.value > 10; }, [ & ]( const Ctx& ) { ++action_count; } );
    fsm.bind(
        State::Idle, Event::Start, State::Paused, []( const Ctx& c ) { return c.value > 5; }, [ & ]( const Ctx& ) { ++action_count; } );

    fsm.start();

    // value=3 → 所有 guard 不通过 → 事件被忽略，状态不变
    fsm.postEvent( Event::Start, Ctx{ 3 } );
    fsm.dispatchEvents();
    CHECK( action_count == 0 );
    CHECK( fsm.currentState() == State::Idle );
    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 16: onEnter / onExit 基本能力
// ============================================================
void test_on_enter_exit_basic() {
    TEST( "onEnter / onExit Basic" );

    std::vector<std::string> trace;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.onEnter( State::Running, [ & ] { trace.push_back( "enter_Running" ); } );
    fsm.onExit( State::Idle, [ & ] { trace.push_back( "exit_Idle" ); } );
    fsm.onEnter( State::Error, [ & ] { trace.push_back( "enter_Error" ); } );
    fsm.onExit( State::Running, [ & ] { trace.push_back( "exit_Running" ); } );

    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.bind( State::Running, Event::Stop, State::Idle );
    fsm.bind( State::Running, Event::Fault, State::Error );
    fsm.bind( State::Error, Event::Reset, State::Idle );

    fsm.start();

    // Idle -> Running: exit_Idle, enter_Running
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );
    CHECK( trace.size() == 2 );
    CHECK( trace[ 0 ] == "exit_Idle" );
    CHECK( trace[ 1 ] == "enter_Running" );

    // Running -> Error: exit_Running, enter_Error
    fsm.postEvent( Event::Fault );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Error );
    CHECK( trace.size() == 4 );
    CHECK( trace[ 2 ] == "exit_Running" );
    CHECK( trace[ 3 ] == "enter_Error" );

    // Error -> Idle: 无 onExit(Error) 无 onEnter(Idle) → 不触发
    fsm.postEvent( Event::Reset );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Idle );
    CHECK( trace.size() == 4 );  // 没有新增

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 17: 自转移不触发 onEnter / onExit
// ============================================================
void test_self_transition_no_enter_exit() {
    TEST( "Self-Transition → No onEnter/onExit" );

    std::vector<std::string> trace;
    int                      tick_count = 0;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Running );
    fsm.onEnter( State::Running, [ & ] { trace.push_back( "enter" ); } );
    fsm.onExit( State::Running, [ & ] { trace.push_back( "exit" ); } );

    fsm.bind( State::Running, Event::Tick, State::Running, {}, [ & ]( const Ctx& ) { ++tick_count; } );

    fsm.start();

    // 自转移 Tick × 3：只触发 action，不触发 onEnter/onExit
    for ( int i = 0; i < 3; ++i ) {
        fsm.postEvent( Event::Tick );
    }
    fsm.dispatchEvents();

    CHECK( fsm.currentState() == State::Running );
    CHECK( tick_count == 3 );
    CHECK( trace.empty() );  // 无 enter/exit 日志

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 18: onEnter/onExit 配合全局转移
// ============================================================
void test_enter_exit_with_global() {
    TEST( "onEnter/onExit + Global Transition" );

    std::vector<std::string> trace;

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.onEnter( State::Error, [ & ] { trace.push_back( "enter_Error" ); } );
    fsm.onExit( State::Idle, [ & ] { trace.push_back( "exit_Idle" ); } );
    fsm.onExit( State::Running, [ & ] { trace.push_back( "exit_Running" ); } );

    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.bindGlobal( Event::Fault, State::Error );  // 任意状态 → Error

    fsm.start();

    // Idle → Running (普通转移)
    fsm.postEvent( Event::Start );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Running );
    CHECK( trace.size() == 1 );  // 仅 exit_Idle (无 enter_Running)
    CHECK( trace[ 0 ] == "exit_Idle" );

    // Running → Error (全局转移)
    fsm.postEvent( Event::Fault );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == State::Error );
    CHECK( trace.size() == 3 );
    CHECK( trace[ 1 ] == "exit_Running" );
    CHECK( trace[ 2 ] == "enter_Error" );

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 19: onEnter 异常 → 回滚 + Fatal
// ============================================================
void test_enter_exception_rollback() {
    TEST( "onEnter Exception → Rollback + Fatal" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.onEnter( State::Running, [] { throw std::runtime_error( "onEnter fail" ); } );

    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.start();

    bool caught = false;
    try {
        fsm.postEvent( Event::Start );
        fsm.dispatchEvents();
    }
    catch ( const std::runtime_error& ) {
        caught = true;
    }
    catch ( ... ) {
    }

    CHECK( caught );
    CHECK( fsm.currentState() == State::Idle );  // 回滚到 Idle
    CHECK( fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 20: onExit 异常 → 回滚 + Fatal
// ============================================================
void test_exit_exception_rollback() {
    TEST( "onExit Exception → Rollback + Fatal" );

    fsm::Fsm<State, Event, Ctx, 8, 16> fsm( State::Idle );
    fsm.onExit( State::Idle, [] { throw std::runtime_error( "onExit fail" ); } );

    fsm.bind( State::Idle, Event::Start, State::Running );
    fsm.start();

    bool caught = false;
    try {
        fsm.postEvent( Event::Start );
        fsm.dispatchEvents();
    }
    catch ( const std::runtime_error& ) {
        caught = true;
    }
    catch ( ... ) {
    }

    CHECK( caught );
    CHECK( fsm.currentState() == State::Idle );  // 回滚
    CHECK( fsm.isFatal() );

    END_TEST();
}

// ============================================================
// Test 21: 越界保护 — bind 超容量枚举值抛异常
// ============================================================
void test_bounds_check_bind() {
    TEST( "Bounds Check — bind with oversized enum" );

    // 故意使用小容量 FSM，再传入越界的枚举值
    fsm::Fsm<State, Event, Ctx, 2 /*StateCap*/, 4 /*EventCap*/> fsm( State::Idle );

    bool threw = false;
    try {
        // State::Error = 3，但 StateCapacity=2 → 应抛异常
        fsm.bind( State::Error, Event::Start, State::Idle );
    }
    catch ( const std::out_of_range& ) {
        threw = true;
    }

    CHECK( threw );

    threw = false;
    try {
        // Event::Reset = 6，但 EventCapacity=4 → 应抛异常
        fsm.bind( State::Idle, Event::Reset, State::Idle );
    }
    catch ( const std::out_of_range& ) {
        threw = true;
    }

    CHECK( threw );

    // 正常值不应抛
    fsm.bind( State::Idle, Event::Start, State::Running );  // si=0, ei=0
    CHECK( true );                                          // 到达此处即成功

    END_TEST();
}

// ============================================================
// Test 22: 越界保护 — onEnter/onExit 超容量抛异常
// ============================================================
void test_bounds_check_enter_exit() {
    TEST( "Bounds Check — onEnter/onExit with oversized enum" );

    fsm::Fsm<State, Event, Ctx, 2, 4> fsm( State::Idle );

    bool threw = false;
    try {
        fsm.onEnter( State::Error, [] {} );  // Error=3 >= 2
    }
    catch ( const std::out_of_range& ) {
        threw = true;
    }
    CHECK( threw );

    threw = false;
    try {
        fsm.onExit( State::Paused, [] {} );  // Paused=2 >= 2
    }
    catch ( const std::out_of_range& ) {
        threw = true;
    }
    CHECK( threw );

    // 正常值不抛
    fsm.onEnter( State::Idle, [] {} );    // Idle=0
    fsm.onExit( State::Running, [] {} );  // Running=1
    CHECK( true );

    END_TEST();
}

// ============================================================
// Test 23: onEnter/onExit 机器人端到端 (解耦硬件)
// ============================================================
void test_robot_e2e_with_enter_exit() {
    TEST( "Robot E2E with onEnter/onExit (Decoupled Hardware)" );

    enum class JState : int { Disabled = 0,
                              Idle,
                              Moving,
                              Holding,
                              Error };
    enum class JEvent : int { PowerOn = 0,
                              MoveTo,
                              PosReached,
                              Tick,
                              Fault,
                              Reset };
    struct JCtx {
        double pos = 0;
        double vel = 0;
    };

    struct Robot {
        bool   motor_on  = false;
        double pos       = 0;
        int    tick_cnt  = 0;
        int    fault_cnt = 0;

        void startMotor() { motor_on = true; }
        void stopMotor() { motor_on = false; }
        void tickMove( const JCtx& c ) {
            pos += c.vel * 0.001;
            ++tick_cnt;
        }
        void onFault() {
            ++fault_cnt;
            stopMotor();
        }
    } robot;

    fsm::Fsm<JState, JEvent, JCtx, 8, 16> fsm( JState::Disabled );

    // —— 状态级硬件动作（写一次，所有入边/出边共用）——
    fsm.onEnter( JState::Moving, [ & ] { robot.startMotor(); } );
    fsm.onExit( JState::Moving, [ & ] { robot.stopMotor(); } );
    fsm.onExit( JState::Disabled, [ & ] { /* cleanup */ } );

    // —— 边级流转动作 ——
    fsm.bind( JState::Disabled, JEvent::PowerOn, JState::Idle, []( const JCtx& c ) { return c.pos >= 0; } );
    fsm.bind( JState::Idle, JEvent::MoveTo, JState::Moving );
    fsm.bind( JState::Moving, JEvent::Tick, JState::Moving, {}, [ & ]( const JCtx& c ) { robot.tickMove( c ); } );
    fsm.bind( JState::Moving, JEvent::PosReached, JState::Holding, [ & ]( const JCtx& ) { return robot.pos >= 1.0; } );
    fsm.bind( JState::Holding, JEvent::MoveTo, JState::Moving );
    fsm.bindGlobal( JEvent::Fault, JState::Error, {}, [ & ]( const JCtx& ) { robot.onFault(); } );
    fsm.bind( JState::Error, JEvent::Reset, JState::Disabled );

    fsm.start();

    // Disabled → Idle (PowerOn)
    fsm.postEvent( JEvent::PowerOn, JCtx{ .pos = 0 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Idle );
    CHECK( !robot.motor_on );

    // Idle → Moving (MoveTo) → onEnter(Moving) 自动启动电机
    fsm.postEvent( JEvent::MoveTo, JCtx{ .pos = 0, .vel = 0.2 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Moving );
    CHECK( robot.motor_on );  // onEnter 触发

    // Tick × 5100 分批推进位置（避免队容 256 溢出丢事件）
    // 注意: 浮点累加 5100 × 0.2 × 0.001 = 1.02, 容忍 epsilon
    for ( int batch = 0; batch < 51; ++batch ) {
        for ( int i = 0; i < 100; ++i )
            fsm.postEvent( JEvent::Tick, JCtx{ .pos = robot.pos, .vel = 0.2 } );
        fsm.dispatchEvents();
    }
    CHECK( robot.pos >= 1.0 );

    // PosReached → Holding → onExit(Moving) 自动停电机
    fsm.postEvent( JEvent::PosReached, JCtx{ .pos = robot.pos } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Holding );
    CHECK( !robot.motor_on );  // onExit(Moving) 触发

    // Holding → Moving again → onEnter(Moving) 再次启动电机
    fsm.postEvent( JEvent::MoveTo, JCtx{ .pos = 0, .vel = 0.1 } );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Moving );
    CHECK( robot.motor_on );

    // Fault 任意状态全局 → Error → onExit(Moving) 停电机 + onFault
    fsm.postEvent( JEvent::Fault );
    fsm.dispatchEvents();
    CHECK( fsm.currentState() == JState::Error );
    CHECK( !robot.motor_on );
    CHECK( robot.fault_cnt == 1 );

    CHECK( !fsm.isFatal() );

    END_TEST();
}

// ============================================================
// 主入口
// ============================================================
int main() {
    printf( "=== Fsm Refactored Integration Test Suite ===\n" );
    printf( "build: " __DATE__ " " __TIME__ "\n\n" );

    test_basic_bind_transitions();
    test_guard_conditions();
    test_internal_actions();
    test_global_priority();
    test_unknown_handler();
    test_self_transition();
    test_exception_safety();
    test_fatal_blocks_events();
    test_multithreaded_post();
    test_queue_overflow();
    test_robot_joint_e2e();
    test_post_exception_consistency();
    test_reset_recovery();
    test_empty_dispatch();
    test_guard_fallthrough();
    test_on_enter_exit_basic();
    test_self_transition_no_enter_exit();
    test_enter_exit_with_global();
    test_enter_exception_rollback();
    test_exit_exception_rollback();
    test_bounds_check_bind();
    test_bounds_check_enter_exit();
    test_robot_e2e_with_enter_exit();

    printf( "=== %d total checks, %d failed ===\n", _total_checks, _fails );
    return _fails > 0 ? 1 : 0;
}
