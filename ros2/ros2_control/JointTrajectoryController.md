本文介绍ControllerInterface的实现类之一，也是规控常用控制器JointTrajectoryController。

1、on_init()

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
flowchart LR
    A([开始 on_init]) --> B[创建 ParamListener<br/>并获取参数 params_]
    B --> C[解析 interpolation_method 字符串<br/>转换为枚举值]
    C --> D{是否抛出异常?}
    D -- 是 --> E[打印错误信息到 stderr]
    E --> F([返回 CallbackReturn::ERROR])
    D -- 否 --> G{allow_nonzero_velocity_at_trajectory_end<br/>是否为 true?}
    G -- 是 --> H[输出 RCLCPP_WARN 废弃警告]
    G -- 否 --> I[跳过警告]
    H --> J([返回 CallbackReturn::SUCCESS])
    I --> J
```

 
