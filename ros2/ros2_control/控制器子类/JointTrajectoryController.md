本文介绍ControllerInterface的实现类之一，也是规控常用控制器JointTrajectoryController。

# 一、生命周期

1、on_init()

![流程图-8](../../.assets/流程图-8.svg)









、update()

```mermaid
---
config:
  themeVariables:
    fontSize: "12px"
  markdownAutoWrap: false
  flowchart:
    wrappingWidth: 10000
    minNodeWidth: 40
---
flowchart TD
    A([开始 update]) --> B{状态 == INACTIVE?}
    B -- 是 --> B1([返回 OK])
    B -- 否 --> C{param_listener_->is_old?}
    C -- 是 --> C1[重新获取 params_<br/>重算 default_tolerances_<br/>若启用 PID 则 update_pids]
    C -- 否 --> D
    C1 --> D[定义 compute_error_for_joint lambda]
    D --> E[读 active_goal<br/>读新外部轨迹消息]
    E --> F{新消息 != 当前<br/>且非挂起目标?}
    F -- 是 --> F1[fill_partial_goal<br/>sort_to_local_joint_order<br/>更新轨迹采样器]
    F -- 否 --> G
    F1 --> G[读当前状态到 state_current_]
    G --> H{有活动轨迹?}
    H -- 否 --> Z[发布状态]
    H -- 是 --> I{首次采样?}
    I -- 是 --> I1[设置轨迹前点<br/>开环用 last_commanded_state_<br/>闭环用 state_current_]
    I -- 否 --> J
    I1 --> J[采样期望点 state_desired_<br/>计算 time_difference 等标志]
    J --> K{到达终点且非保持<br/>且 cmd_timeout 超时?}
    K -- 是 --> K1[WARN 命令超时<br/>切保持位置]
    K -- 否 --> L
    K1 --> L[逐关节计算误差并检查容差]
    L --> M{运动中容差违反?}
    M -- 是 --> M1[tolerance_violated_while_moving = true]
    M -- 否 --> N
    M1 --> N{终点容差违反?}
    N -- 是 --> N1[outside_goal_tolerance = true<br/>检查 goal_time_tolerance]
    N -- 否 --> O
    N1 --> O{容差满足且 within_goal_time?}
    O -- 是 --> P[若 PID 适配器: 计算 tmp_command_<br/>按接口类型写入命令<br/>更新 last_commanded_state_]
    O -- 否 --> Q
    P --> Q{有 active_goal?}
    Q -- 是 --> R[发送 Feedback<br/>检查 Abort / Succeed / 超时]
    Q -- 否 --> S{容差违反且无挂起目标?}
    S -- 是 --> S1[ERROR 保持位置]
    S -- 否 --> T{超时且无挂起目标?}
    T -- 是 --> T1[ERROR 保持位置]
    T -- 否 --> Z
    R --> Z
    S1 --> Z
    T1 --> Z
    Z --> Z1([返回 OK])
```