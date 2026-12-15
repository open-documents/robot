



# 、啊
```
# /opt/ros/humble/share/controller_manager_msgs/srv/SwitchController.srv
string[] activate_controllers             # 要激活的控制器名列表
string[] deactivate_controllers           # 要停用的控制器名列表
string[] start_controllers                # 已弃用。传入时，会警告，但是还是将其拼接到activate_controllers后
string[] stop_controllers                 # 已弃用。传入时，会警告，但是还是将其拼接到deactivate_controllers后
int32 strictness                          # 严格模式。STRICT：预检查任一名字不存在 / 状态不对，直接失败，即请求里包含的控制器必须全部成功；BEST_EFFORT：未知名字只警告，其余继续，即某个控制器激活失败不影响其他控制器
int32 BEST_EFFORT=1
int32 STRICT=2
bool start_asap                           # 已弃用，等价于 activate_asap
bool activate_asap                        # 接口就绪后尽快激活：Humble 中 activate_controllers_asap() 目前等价于 activate_controllers()
builtin_interfaces/Duration timeout       # 服务等待 RT 线程完成切换的超时；{0,0} 时 CM 实际使用 1 秒默认值并打日志
---
bool ok
```



spawner是ROS 2 controller_manager包自带的命令行可执行程序，用来在 launch 启动时向正在运行的controller_manager加载并激活控制器。它内部做的事：

以指定的--controller-manager为服务名，通过controller_manager的load_controller、/configure_controller、/switch_controller 等服务完成加载、配置、激活；
等待 controller_manager 服务就绪，超时时间由 --controller-manager-timeout 120 指定（避免运动控制节点还没起来就失败）；
参数名列表里带 --inactive（即代码里的 *inactive），就只加载并配置但不激活，留待之后由 controller_stopper / 其他节点切换；
完成后进程退出，返回码供 launch 判断成败。



```c++
freedrive_mode_controller_spawner = Node(
    package="controller_manager",
    executable="spawner",
    condition=UnlessCondition(use_fake_hardware),
    arguments=[
        "freedrive_mode_controller",
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "120",
        *inactive,
    ],
)
```






