# Fsm — 面向工业机器人场景的单头文件 C++ 有限状态机

`Fsm` 是一个 **header-only**、**类型安全**、**线程安全** 的 C++ 有限状态机模板库，专门为机器人、自动驾驶、工业控制等对可靠性和异常安全有严格要求的场景设计。

- **单头文件**，无外部依赖（标准库即可）
- C++14 兼容
- 完整的 UML 状态机语义：entry / exit / transition / guard / internal action / global transition
- 生产级线程安全：多生产者投递事件 + 单消费者串行分发
- `Fatal Error` 安全模式：业务异常自动急停，防止硬件进入不可控状态
- 可恢复设计：支持从致命异常中 `reset()` 恢复

---

## 快速开始

```cpp
#include "fsm.h"

// 1. 定义状态和事件（类型安全枚举）
enum class State { Idle, Running, Error };
enum class Event { Start, Stop, Fault, Recover };

// 2. 创建状态机
fsm::Fsm<State, Event> robot(State::Idle);

// 3. 注册转移规则
robot.onTransition(State::Idle,  Event::Start, State::Running);
robot.onTransition(State::Running, Event::Stop,  State::Idle);
robot.onTransition(State::Running, Event::Fault, State::Error);
robot.onTransition(State::Error,  Event::Recover, State::Idle);

// 4. 注册状态回调
robot.onEnter(State::Running, []{ /* 启动电机 */ });
robot.onExit(State::Running,  []{ /* 停止电机 */ });

// 5. 启动并运行
robot.start();

robot.postEvent(Event::Start);   // Idle → Running
robot.dispatchEvents();          // 执行队列中的事件

// 6. 在控制循环中持续运行
while (running) {
    robot.postEvent(parseInput());
    robot.dispatchEvents();
}
```

---

## 核心能力

### 完整的 UML 状态机语义

| 概念 | API | 说明 |
|------|-----|------|
| Entry Action | `onEnter(state, callback)` | 进入状态时触发 |
| Exit Action | `onExit(state, callback)` | 离开状态时触发 |
| Transition | `onTransition(from, event, to, guard?, action?)` | 状态流转（支持 Guard 条件 + Action） |
| Internal Action | `onInternal(state, event, callback)` | 状态内部动作，不切换状态 |
| Global Transition | `onGlobalTransition(event, to, guard?, action?)` | 任意状态下对特定事件的全局响应 |
| Unknown Handler | `onUnknownTransition(handler)` | 未匹配事件的兜底处理 |

**转移执行顺序**（严格遵守 UML 规范）：

```
callExit(old_state) → action(ctx) → set_state(new) → callEnter(new_state)
```

### 事件处理优先级（经过 4 轮迭代修正）

```
1. Global Transition (最高)  — 急停、断电等无条件优先
2. Normal Transition          — 常规状态流转
3. Internal Action  (最低)    — 状态内部动作
```

这意味着你可以注册一个全局 `ESTOP` 事件，它在**任何状态**下都会优先被处理，不会被某个状态的 `onInternal` 拦截。

### Guard 条件转移

同一 `(from, event)` 对支持注册多条规则，Guard 逐一匹配，第一条通过即生效：

```cpp
robot.onTransition(State::Idle, Event::Command, State::Walk,
    [&](const auto& ctx) { return ctx.speed > 0; },  // Guard: 速度 > 0
    [&](const auto& ctx) { startWalking(ctx.speed); } // Action
);

robot.onTransition(State::Idle, Event::Command, State::Turn,
    [&](const auto& ctx) { return ctx.angle != 0; },  // Guard: 需要转弯
    [&](const auto& ctx) { startTurning(ctx.angle); }
);

robot.onTransition(State::Idle, Event::Command, State::Idle,
    {},  // 无条件兜底
    []{ log("command ignored, nothing to do"); }
);
```

### 事件上下文（Event Context）

通过模板参数 `EventContext` 传递事件携带的数据，在 Guard 和 Action 中可用：

```cpp
struct MoveCmd { double x; double y; double speed; };

fsm::Fsm<State, Event, MoveCmd> robot(State::Idle);

robot.onTransition(State::Idle, Event::Move, State::Moving,
    [](const MoveCmd& cmd) { return cmd.speed > 0.0; },
    [](const MoveCmd& cmd) { startMove(cmd); }
);

MoveCmd cmd{1.0, 0.0, 0.5};
robot.postEvent(Event::Move, cmd);
```

---

## 线程安全模型

### 多生产者 — 单消费者

```
  [硬件中断]──┐
  [ROS回调] ──┤  postEvent()    ┌──────────────┐   dispatchEvents()
  [网络消息]──┘  (任意线程)  →   │  Event Queue  │   (固定 Tick 线程)
                               └──────────────┘
```

- **`postEvent()`**：线程安全，任意线程调用。采用 `std::mutex` 保护队列，有界队列 + Drop-Oldest 策略防 OOM。
- **`dispatchEvents()`**：单线程调用（由 `_is_dispatching` 原子标志兜底防重入），串行消费，无需考虑回调并发问题。
- **`currentState()` / `isFatal()`**：全部 `std::atomic`，任意线程无锁读取。

### 内存序

所有 `std::atomic` 操作使用精确的最小内存序（`acquire`/`release`/`relaxed`），在保证正确性的前提下避免不必要的内存屏障开销。关键同步链：

```
reset():  fatal.store(release)  ──→  dispatchEvents(): fatal.load(acquire) → break
          is_dispatching.load(acquire) ←── DispatchGuard: flag.store(release)
```

---

## 异常安全

### Fatal Error 模式

状态机在处理转移的过程中（`callExit` → `action` → `callEnter`）如果任意步骤抛出异常：

1.  **状态回滚**：`_current_state` 回滚到转移前的状态
2.  **急停标志**：`_fatal_error = true`，拒绝处理后续事件
3.  **异常透传**：异常继续向上抛出，交给调用方处理
4.  **`_is_dispatching` 保证复位**：RAII 守卫确保 dispatch 标志不会永久死锁

```cpp
try {
    robot.postEvent(some_event);
    robot.dispatchEvents();
} catch (const std::exception& e) {
    // 1. 检查状态机已进入 Fatal 模式
    assert(robot.isFatal());
    // 2. 触发物理急停（锁死电机、切断电源）
    emergencyStop();
    // 3. 尝试恢复
    robot.reset(State::Safe);
}
```

### `reset()` 恢复流程

```cpp
void reset(StateEnum safe_state);
```

1. 置 `_fatal_error = true`，拒绝新事件投递
2. 自旋等待当前 dispatch 安全退出
3. 清空事件队列
4. 重置 `_current_state`、`_fatal_error`、`_started` 到干净状态
5. 外部可重新调用 `start()` 恢复运行

---

## 完整 API 参考

### 构造

```cpp
explicit Fsm(StateEnum initial_state, size_t max_queue_size = 100);
```

| 参数 | 说明 |
|------|------|
| `initial_state` | 初始状态 |
| `max_queue_size` | 事件队列最大容量，超出时 Drop-Oldest |

### 生命周期

| 方法 | 说明 |
|------|------|
| `start()` | 启动状态机，触发初始状态的 `onEnter` |
| `reset(safe_state)` | 从致命错误恢复，回退到安全状态 |
| `currentState()` | 获取当前状态（线程安全） |
| `isFatal()` | 是否处于致命错误模式（线程安全） |

### 规则注册

| 方法 | 说明 |
|------|------|
| `onEnter(state, callback)` | 进入状态回调 |
| `onExit(state, callback)` | 离开状态回调 |
| `onTransition(from, event, to, guard?, action?)` | 状态转移规则 |
| `onInternal(state, event, callback)` | 状态内部动作 |
| `onGlobalTransition(event, to, guard?, action?)` | 全局转移规则 |
| `onUnknownTransition(handler)` | 未匹配事件处理器 |

### 事件驱动

| 方法 | 说明 |
|------|------|
| `postEvent(event, ctx?)` | 异步投递事件（线程安全） |
| `dispatchEvents()` | 串行消费并处理队列中的事件 |

### 日志

| 方法 | 说明 |
|------|------|
| `setLogger(logger, state_to_str?, event_to_str?)` | 注入日志回调 + 名称映射 |

---

## 模板参数

```cpp
template <typename StateEnum,
          typename EventEnum,
          typename EventContext = EmptyContext,
          size_t StateCapacity = 32,
          size_t TransitionCapacity = 128>
struct Fsm;
```

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `StateEnum` | — | 状态枚举类型 |
| `EventEnum` | — | 事件枚举类型 |
| `EventContext` | `EmptyContext` | 事件上下文类型 |
| `StateCapacity` | `32` | 状态数量上限（预分配哈希表） |
| `TransitionCapacity` | `128` | 转移规则数量上限（预分配哈希表） |

所有容器在构造时 `reserve()`，运行时无动态扩容，内存分配完全确定。

---

## 实际使用示例：机器人关节状态机

```cpp
enum class JointState { Disabled, Homing, Idle, Moving, Braked, Error };
enum class JointEvent { Enable, HomeDone, MoveCmd, Stop, Estop, FaultClear };

struct JointCtx { double target_pos; double velocity; };

fsm::Fsm<JointState, JointEvent, JointCtx> joint(JointState::Disabled);

// === 常规转移 ===
joint.onTransition(JointState::Disabled, JointEvent::Enable, JointState::Homing,
    {}, []{ powerOnMotor(); }
);
joint.onTransition(JointState::Homing, JointEvent::HomeDone, JointState::Idle,
    [](const JointCtx&) { return homingComplete(); }
);
joint.onTransition(JointState::Idle, JointEvent::MoveCmd, JointState::Moving,
    [](const JointCtx& ctx) { return isValid(ctx.target_pos); },
    [](const JointCtx& ctx) { sendTrajectory(ctx.target_pos, ctx.velocity); }
);

// === 任何状态 → 急停 ===
joint.onGlobalTransition(JointEvent::Estop, JointState::Braked,
    {}, []{ engageBrake(); cutPower(); }
);

// === 异常状态恢复 ===
joint.onTransition(JointState::Braked, JointEvent::FaultClear, JointState::Disabled,
    {}, []{ clearFaultLatch(); }
);

// === 日志 ===
joint.setLogger(
    [](const std::string& msg) { ROS_INFO("%s", msg.c_str()); },
    [](int s) { return JointStateNames[s]; },
    [](int e) { return JointEventNames[e]; }
);

// === 运行时 ===
joint.start();
joint.postEvent(JointEvent::Enable);    // Disabled → Homing
joint.dispatchEvents();

joint.postEvent(JointEvent::Estop);     // 任意 → Braked, 优先于一切！
joint.dispatchEvents();

joint.postEvent(JointEvent::FaultClear);// Braked → Disabled
joint.dispatchEvents();
```

---

## 性能特性

| 指标 | 说明 |
|------|------|
| 状态查找 | O(1) 哈希表 |
| 转移匹配 | O(1) 哈希查找 + O(n) Guard 遍历（n = 同 key 规则数） |
| postEvent 锁竞争 | 仅锁队列操作，Guard/Action 在锁外执行 |
| 内存分配 | 构造时全部 reserve，运行时零堆分配（除 `std::function` 捕获） |
| 事件队列 | 有界，默认 100，Drop-Oldest |

---

## 设计原则

1. **显式优于隐式**：构造 → 注册 → `start()` → `dispatchEvents()` 生命周期明确，无隐式自动启动。
2. **Crash Early, Recover Safely**：异常不静默吞，先急停再恢复，绝不带着不一致的硬件状态继续运行。
3. **库不拥有线程**：你控制 `dispatchEvents()` 的调用频率和所在线程，适配任何调度框架（ROS2 executor、裸 RTOS tick、`std::thread` 循环）。
4. **确定性内存**：模板参数预分配，无运行时 rehash，适合实时系统。

---

## 许可证

[待定]

## 兼容性

- C++14 及以上
- 编译器：GCC 7+, Clang 5+, MSVC 2017+
