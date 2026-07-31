# FSM — 基于二维数组查表的 Mealy 型状态机

极简、O(1) 确定性路由的有限状态机，专为机器人硬实时控制场景设计。

## 特性

| 特性 | 说明 |
|------|------|
| **O(1) 路由** | `State × Event` 二维数组直接索引，无哈希计算，无 rehashing 抖动 |
| **Guard 链** | 同一 (State, Event) 可注册多条规则，按注册顺序依次评估 guard |
| **全局转移** | `bindGlobal(event, to)` 优先级高于状态转移，任意状态收到事件即触发 |
| **onEnter / onExit** | 状态级回调，只写一次，所有入边/出边共用——解耦硬件动作与流转控制 |
| **自转移** | `from == to` 实现内部动作（如 Tick 计数），不触发 onEnter/onExit |
| **越界保护** | 配置阶段对 state/event 索引做 `out_of_range` 检查，热路径 `assert` |
| **异常安全** | 回调抛出异常 → Fatal 锁定，状态停机，上层感知异常后决策 |
| **单线程 dispatch** | `dispatchEvents()` 须由主线程调用，所有回调在调用线程同步执行 |

## 快速开始

```cpp
#include "utils/fsm/fsm.h"

enum class State { Disabled, Idle, Moving, Error };
enum class Event { PowerOn, MoveTo, PosReached, Fault, Reset };

struct Ctx {
    double target;
    double current;
};

// StateCapacity=8, EventCapacity=16, max_queue=128
fsm::Fsm<State, Event, Ctx, 8, 16> fsm(State::Disabled, /*max_queue*/ 128);
```

## API 全览

### 规则注册

```cpp
// 状态转移: from + event → to
fsm.bind(State::Idle, Event::MoveTo, State::Moving,
    /*guard*/ [](const Ctx& c) { return c.target > 0; },
    /*action*/ [](const Ctx& c) { std::cout << "moving to " << c.target; });

// 全局转移: 任意状态收到 Fault → Error（优先级最高）
fsm.bindGlobal(Event::Fault, State::Error,
    {},  // 无条件 guard
    [](const Ctx&) { /* 紧急停机 */ });

// 自转移 (内部动作): 状态不变，仅触发 action
fsm.bind(State::Moving, Event::Tick, State::Moving,
    {}, [&](const Ctx& c) { pid.update(c.current); });

// 未知转移处理器
fsm.onUnknown([](State s, Event e, const Ctx&) {
    std::cerr << "No rule for state=" << (int)s << " event=" << (int)e;
});
```

### 状态级回调

```cpp
// 进入 Moving 时启动电机——只写一次，所有入边共用
fsm.onEnter(State::Moving, [&] { motor.start(); });

// 离开 Moving 时停止电机——只写一次，所有出边共用
fsm.onExit(State::Moving, [&] { motor.stop(); });

// 自转移不触发 onEnter/onExit（避免重复启停电机）
fsm.bind(State::Moving, Event::Tick, State::Moving,
    {}, [&](const Ctx& c) { pid.step(c); });
```

### 运行时

```cpp
fsm.start();                                       // 激活状态机

fsm.postEvent(Event::PowerOn);                     // 入队事件
fsm.postEvent(Event::MoveTo, Ctx{1.0, 0.0});      // 带上下文入队

fsm.dispatchEvents();                              // 主线程统一处理队列

auto state = fsm.currentState();                   // 查询当前状态
bool fatal = fsm.isFatal();                        // 是否已致命锁定

// 硬复位：从任意状态回到安全状态
fsm.reset(State::Disabled);

// 日志
fsm.setLogger(
    [](const std::string& msg) { std::cout << msg << std::endl; },
    /*state→name*/ [](int i) -> std::string {
        switch (i) { case 0: return "Disabled"; ... }
    },
    /*event→name*/ [](int i) -> std::string {
        switch (i) { case 0: return "PowerOn"; ... }
    }
);
```

## 执行模型

### dispatchEvents() 流程

```
while (队列非空) {
    取一个事件 → process(event, ctx)
}

process:  全局规则 → 状态规则 → Unknown handler → Ignored
```

### 单条规则执行 (execute)

```text
                    自转移?
                   /     \
                 Yes     No
                  |       |
                  |    onExit(old)
                  |    action(ctx)
                  |    onEnter(to)
                  |       |
                  +---+---+
                      |
                 store(newState)
```

- **自转移** (`from == to`): 跳过 onEnter/onExit，仅执行 action
- **异常**: 任一回调抛异常 → `fatal=true`, state 不变, rethrow

### 线程模型

```
┌─ 任意线程 ──────────┐      ┌─ 主线程 (唯一句柄) ──┐
│  postEvent(e1)      │      │  dispatchEvents()     │
│  postEvent(e2)      │ ──→  │    process(e1)        │
│  postEvent(e3)      │ 队列 │    process(e2)        │
│  ...                │      │    process(e3)        │
└─────────────────────┘      └───────────────────────┘
```

- `postEvent()` 线程安全，可多生产者
- `dispatchEvents()` 必须由**主线程**单点调用，所有回调在调用线程同步执行
- 不内置跨线程调度机制——若回调需跑在特定线程，由业务层自行 dispatch

## 模板参数

```cpp
template <typename StateEnum,      // 状态枚举 (int 可转为 size_t)
          typename EventEnum,      // 事件枚举 (int 可转为 size_t)
          typename EventContext = fsm::EmptyContext,
          size_t StateCapacity = 32,   // 状态枚举上限
          size_t EventCapacity = 128>  // 事件枚举上限
struct Fsm;
```

- `StateCapacity` / `EventCapacity`: 控制二维数组大小。配置阶段超容抛 `std::out_of_range`
- `max_queue_size`: 构造函数参数，默认 100；队列满时丢弃最旧事件并打印 WARN 日志

## 内存模型

```
_table[StateCapacity][EventCapacity]  = 二维 std::vector<Rule> (共 StateCapacity × EventCapacity 个 vector)
_global[EventCapacity]                = 一维 std::vector<Rule>
_onEnter[StateCapacity]               = 一维 std::function<void()>
_onExit[StateCapacity]                = 一维 std::function<void()>
```

默认配置 `StateCapacity=32, EventCapacity=128` 下，仅空壳数组即约 4KB（4096 个空 vector 的元数据），适用于每个进程实例化少量 FSM 对象的场景。

## 完整示例：关节电机控制

```cpp
#include <cassert>
#include <cstdio>
#include "utils/fsm/fsm.h"

enum class JState { Disabled, Idle, Moving, Holding, Error };
enum class JEvent { PowerOn, MoveTo, PosReached, Tick, Fault, Reset };
struct JCtx { double pos, vel; };

struct Joint {
    bool   motor_on = false;
    double pos = 0;
    int    tcnt = 0;
    void   start_motor() { motor_on = true; }
    void   stop_motor()  { motor_on = false; }
} joint;

int main() {
    fsm::Fsm<JState, JEvent, JCtx> fsm(JState::Disabled);

    // ── 状态级：硬件耦合在此解除 ──
    fsm.onEnter(JState::Moving, [&] { joint.start_motor(); });
    fsm.onExit(JState::Moving,  [&] { joint.stop_motor(); });

    // ── 流转：仅描述状态转移逻辑 ──
    fsm.bind(JState::Disabled, JEvent::PowerOn,  JState::Idle);
    fsm.bind(JState::Idle,     JEvent::MoveTo,   JState::Moving,
        [](const JCtx& c) { return c.pos >= 0; });            // guard
    fsm.bind(JState::Moving,   JEvent::Tick,     JState::Moving,
        {}, [](const JCtx& c) { joint.pos += c.vel * 0.001; }); // 自转移
    fsm.bind(JState::Moving,   JEvent::PosReached, JState::Holding,
        [](const JCtx&) { return joint.pos >= 1.0; });
    fsm.bind(JState::Holding,  JEvent::MoveTo,   JState::Moving);
    fsm.bindGlobal(JEvent::Fault, JState::Error);              // 全局转移
    fsm.bind(JState::Error,    JEvent::Reset,     JState::Disabled);

    fsm.start();

    // 运行
    fsm.postEvent(JEvent::PowerOn);
    fsm.postEvent(JEvent::MoveTo, JCtx{0, 0.2});
    fsm.dispatchEvents();
    assert(fsm.currentState() == JState::Moving);
    assert(joint.motor_on);  // onEnter(Moving) 已触发

    // Tick 驱动运动
    for (int i = 0; i < 5000; ++i)
        fsm.postEvent(JEvent::Tick, JCtx{joint.pos, 0.2});
    fsm.dispatchEvents();

    // 到达目标
    fsm.postEvent(JEvent::PosReached);
    fsm.dispatchEvents();
    assert(fsm.currentState() == JState::Holding);
    assert(!joint.motor_on); // onExit(Moving) 已触发

    return 0;
}
```
