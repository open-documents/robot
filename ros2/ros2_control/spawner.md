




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






