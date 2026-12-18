本文介绍ROS Control框架的核心组件ControllerManager。本文从ControllerManager构造函数入手。ControllerManager有2个构造函数重载，本文介绍其中一个构造函数，且走其中在节点参数中定义了robot_description的分支。构造函数主要做3件事情：

- 实例化ResourceManager、Executor、Loader、ChainableLoader；
- 初始化ResourceManager；
- 初始化各类Service；

```

```

# 一、初始化ResourceManager

完整的调用链如下：

```
ControllerManager::init_resource_manager()
  → resource_manager_->load_urdf(robot_description)
    → parse_control_resources_from_urdf(urdf)     // 1. 解析 URDF 得到 HardwareInfo 列表
    → load_and_initialize_components(...)         // 2. 遍历各 HardwareInfo，按类型分发
      → load_and_initialize_system()              // 类型为system的分发方法，或 actuator / sensor
        → load_hardware()                         // pluginlib 加载插件
        → initialize_hardware()                   // 调用 on_init() 等
        → import_state_interfaces()               // 注册状态接口
        → import_command_interfaces()             // 注册命令接口

  → get_components_status()            // 获取所有组件当前状态
  → set_components_to_state("hardware_components_initial_state.unconfigured", UNCONFIGURED)
  → set_components_to_state("hardware_components_initial_state.inactive", INACTIVE)
      → resource_manager_->set_component_state(component, INACTIVE)
        → configure_hardware()
          → hardware.configure()       // on_configure() → INACTIVE
  → 其余组件默认激活
      → resource_manager_->set_component_state(component, ACTIVE)
        → configure_hardware()         // on_configure()（如尚未配置）
        → activate_hardware()
          → hardware.activate()        // on_activate() → ACTIVE
```

## 1、load_urdf()阶段

load_urdf()阿阶段完成5件事情：

### 1）URDF解析

解析URDF中所有<ros2_control>标签，每个标签转换为HardwareInfo结构体。具体而言，每个<ros2_control>标签的name属性作为硬件组件标识，type属性决定组件类别（system、actuator 或 sensor）。标签内部的<hardware><plugin>指定要加载的插件名，<joint>、<sensor>、<gpio> 子标签则定义了该硬件将导出哪些状态接口（state_interface）和命令接口（command_interface）。

下面是一个简单例子：

```xml
<ros2_control name="MyRobotSystem" type="system" is_async="true">
  <hardware>
    <plugin>my_robot_hardware/MyRobotSystem</plugin>
    <param name="can_interface">can0</param>
  </hardware>
  <joint name="joint1">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <sensor name="imu_sensor">
    <state_interface name="orientation.x"/>
    <state_interface name="angular_velocity.z"/>
  </sensor>
</ros2_control>
```

其中：

- <ros2_control>标签的is_async属性：定义，通常配合<properties>标签下的异步线程参数（如 thread_priority、affinity、scheduling_policy）；

转换后：

```
HardwareInfo {
  name: "MyRobotSystem",
  type: "system",
  hardware_plugin_name: "my_robot_hardware/MyRobotSystem",
  hardware_parameters: { "can_interface" -> "can0" },
  joints: [
    ComponentInfo {
      name: "joint1",
      command_interfaces: [ { name: "position" } ],
      state_interfaces: [ { name: "position" }, { name: "velocity" } ]
    }
  ],
  sensors: [
    ComponentInfo {
      name: "imu_sensor",
      state_interfaces: [ { name: "orientation.x" }, { name: "angular_velocity.z" } ]
    }
  ],
  gpios: [],
  original_xml: "<ros2_control ...>...</ros2_control>"
}
```



### 2）按类型分发初始化过程

将各个<ros_control>标签解析为若干对应的HardwareInfo后，根据硬件类型，进入到不同的初始化过程，本文以System类型进行介绍。

#### 2.1 pluginlib 动态加载

根据解析出的插件名，ResourceManager 通过pluginlib从已注册的插件库中创建对应的硬件接口实例。硬件组件本质上是继承自 SystemInterface、ActuatorInterface 或 SensorInterface 的 C++ 类，以 pluginlib 插件形式导出。硬件组件通过pluginlib以共享库形式动态加载，注册涉及三个环节：

1）C++ 源码中的宏导出：在硬件类的 .cpp 文件末尾（命名空间关闭之后），使用 PLUGINLIB_EXPORT_CLASS 宏。其中，第二个参数根据硬件类型选择SystemInterface、ActuatorInterface或SensorInterface。

```c++
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  my_robot_hardware::MyRobotSystem,      // 具体硬件类
  hardware_interface::SystemInterface    // 基类
)
```
2）XML 插件描述文件：在包中创建`<my_hardware_interface_package>.xml`，声明库路径与类名。其中，name 属性即URDF中<plugin>标签引用的插件名，type 必须与PLUGINLIB_EXPORT_CLASS的第一个参数一致。

```xml
<library path="my_robot_hardware">
  <class name="my_robot_hardware/MyRobotSystem" 
         type="my_robot_hardware::MyRobotSystem"                          # 与PLUGINLIB_EXPORT_CLASS的第一个参数一致
         base_class_type="hardware_interface::SystemInterface">           # 与PLUGINLIB_EXPORT_CLASS的第二个参数一致
    <description>My robot system hardware interface</description>
  </class>
</library>
```
3）CMake 导出插件描述：在 CMakeLists.txt 中，将XML文件导出给hardware_interface包，同时需要find_package(pluginlib REQUIRED) 并在 ament_target_dependencies 中加入 pluginlib。

```cmake
pluginlib_export_plugin_description_file(
  hardware_interface
  my_robot_hardware.xml
)
```


完成上述步骤并编译安装后，ResourceManager 通过 pluginlib::ClassLoader 按 hardware_plugin_name 查找并实例化对应硬件类。



#### 2.2 调用 on_init() 初始化
插件实例化后，框架调用HardwareComponentInterface::init()，内部会执行各插件的on_init()生命周期方法。硬件开发者在此回调中完成参数读取、通信通道建立、缓冲区分配等准备工作。init() 还会根据HardwareInfo中的is_async标志决定是否启动异步处理线程。

1）on_init()方法的形参类型为HardwareInfo，最新版本为ComponentInterfaceParams，该结构体包含：

- hardware_info：从 URDF 解析得到的HardwareInfo对象，含名称、类型、关节/传感器接口定义、硬件参数等；
- executor：`std::weak_ptr<rclcpp::executors::MultiThreadedExecutor>`，指向Controller Manager的执行器。若硬件组件需要创建自己的 ROS 节点（如异步通信），可在此获取并添加节点。需要注意：不应在on_init中使用该executor调用cancel()或阻塞式回调（如 spin()）；

2）on_init()方法的返回值为hardware_interface::CallbackReturn 枚举

- CallbackReturn::SUCCESS：所有必需数据已提供且可解析，初始化成功；
- CallbackReturn::ERROR：发生错误或数据缺失，初始化失败；

on_init() 完成后，硬件处于 UNCONFIGURED 状态。这意味着接口对象虽已存在于内部存储中，但尚未加入“可用列表”，控制器无法 claim。接口变为可用发生在后续状态转换如下：



| 状态 | 触发方法 | 接口可用性 |
| --- | --- | --- |
| **UNCONFIGURED** | `on_init` | 通信未启动，无接口可用 |
| **INACTIVE** | `on_configure` | 状态接口可读；命令接口（System/Actuator）尚不可用 |
| **ACTIVE** | `on_activate` | 状态可读，命令接口可用，命令发送到硬件 |

#### 2.3 接口导入与注册
在initialize_hardware()内部调用完on_init()完成后，会进一步调用两个导入函数：

- System：import_state_interfaces() + import_command_interfaces()
- Actuator：import_state_interfaces() + import_command_interfaces()
- Sensor：仅 import_state_interfaces()

两个导入函数内部会分别调用硬件的export_state_interfaces()和export_command_interfaces() 方法，并将方法返回的接口对象插入ResourceStorage的内部映射表（state_interface_map_ / command_interface_map_）。



#### 2.4 接口校验
若 validate_interfaces=true（默认），会调用validate_storage(hardware_info) 检查URDF声明的接口是否与实际导出的接口一致，不一致则抛出异常。


## 2、状态转换阶段
load_urdf() 返回后，get_components_status()获取所有组件的当前状态，然后依次处理三类节点参数，使用resource_manager_->set_component_state()对每类参数中的每个插件进行处理：

- 1、hardware_components_initial_state.unconfigured：保持在 UNCONFIGURED，不调用 configure()；
- 2.1、hardware_components_initial_state.inactive：调用resource_manager_->set_component_state(xx, INACTIVE)，内部执行configure_hardware()，触发 on_configure()，硬件进入 INACTIVE；
- 2.2、configure_components_on_start（已废弃）：同上。需要注意的是，如果该项指定了，则2.1指定的组件不走该流程；
- 3.1、除上述未指定的剩余插件：调用resource_manager_->set_component_state(xx, ACTIVE)，内部先执行configure_hardware（触发on_configure())，再执行activate_hardware（触发 on_activate(）)，直接进入 ACTIVE；
- 3.2、activate_components_on_start（已废弃）：同上。需要注意的是，如果该项指定了，则只有该项指定的组件走该流程，而非剩余组件；

下面是调用方法及组件状态转换图示：

![图片](../../.assets/image-20261216-104411-aa2cf6e8.png) 

### 2.1 configure_hardware()
configure_hardware()内部做下面件事情：

- 触发硬件类的on_configure()方法：调用包装类的configure()方法，内部调用硬件的on_configure()，硬件状态从UNCONFIGURED变为INACTIVE；
- 将状态接口加入可用列表：如果配置成功，则通过硬件名称从state_interface_map_找到硬件导出的所有状态接口，检查重复后，将状态接口加入到可用列表available_state_interfaces_中；
- 将命令接口加入可用列表：如果配置成功，则通过硬件名称从command_interface_map_找到硬件导出的所有状态接口，检查重复后，将状态接口加入到可用列表command_interface_map_中；





# 二、初始化Service
初始化完ResourceManager后，接下来ControllerManager::init_services()来初始化各类Service供外部调用，如下：

| Service名称 |  | Service功能 |
| :---: | :---: | :---: |
| ~/load_controller |  | 供spawner脚本请求，来加载指定的controller |
|  |  |  |


# 附录
## ros_control_node源码
```c++
using namespace std::chrono_literals;
namespace
{
int const kSchedPriority = 50;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Executor> executor =
    std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  std::string manager_node_name = "controller_manager";

  auto cm = std::make_shared<controller_manager::ControllerManager>(executor, manager_node_name);

  const bool use_sim_time = cm->get_parameter_or("use_sim_time", false);

  // 与标准 ros2_control_node 一致：仅在 RT 内核上默认锁定内存
  const bool has_realtime = realtime_tools::has_realtime_kernel();
  const bool lock_memory = cm->get_parameter_or<bool>("lock_memory", has_realtime);
  if (lock_memory)
  {
    const auto lock_result = realtime_tools::lock_memory();
    if (!lock_result.first)
    {
      RCLCPP_WARN(cm->get_logger(), "Unable to lock the memory: '%s'", lock_result.second.c_str());
    }
  }

  RCLCPP_INFO(cm->get_logger(), "update rate is %d Hz", cm->get_update_rate());
  const int thread_priority = cm->get_parameter_or<int>("thread_priority", kSchedPriority);
  RCLCPP_INFO(
    cm->get_logger(), "Spawning %s RT thread with scheduler priority: %d", cm->get_name(),
    thread_priority);

  std::thread cm_thread(
    [cm, thread_priority, use_sim_time]()
    {
      // 可选：CPU 亲和性（参数 cpu_affinity: int 或 int[]）
      rclcpp::Parameter cpu_affinity_param;
      if (cm->get_parameter("cpu_affinity", cpu_affinity_param))
      {
        std::vector<int> cpus = {};
        if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        {
          cpus = {static_cast<int>(cpu_affinity_param.as_int())};
        }
        else if (cpu_affinity_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
        {
          const auto cpu_affinity_param_array = cpu_affinity_param.as_integer_array();
          std::for_each(
            cpu_affinity_param_array.begin(), cpu_affinity_param_array.end(),
            [&cpus](int cpu) { cpus.push_back(static_cast<int>(cpu)); });
        }
        const auto affinity_result = realtime_tools::set_current_thread_affinity(cpus);
        if (!affinity_result.first)
        {
          RCLCPP_WARN(
            cm->get_logger(), "Unable to set the CPU affinity : '%s'",
            affinity_result.second.c_str());
        }
      }

      if (!realtime_tools::configure_sched_fifo(thread_priority))
      {
        RCLCPP_WARN(
          cm->get_logger(),
          "Could not enable FIFO RT scheduling policy: with error number <%i>(%s). See "
          "[https://control.ros.org/master/doc/ros2_control/controller_manager/doc/userdoc.html] "
          "for details on how to enable realtime scheduling.",
          errno, strerror(errno));
      }
      else
      {
        RCLCPP_INFO(
          cm->get_logger(), "Successful set up FIFO RT scheduling policy with priority %i.",
          thread_priority);
      }

      // for calculating sleep time
      auto const period = std::chrono::nanoseconds(1'000'000'000 / cm->get_update_rate());
      auto const cm_now = std::chrono::nanoseconds(cm->now().nanoseconds());
      std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds>
        next_iteration_time{cm_now};

      // for calculating the measured period of the loop
      rclcpp::Time previous_time = cm->now();

      while (rclcpp::ok())
      {
        auto const current_time = cm->now();
        auto const measured_period = current_time - previous_time;
        previous_time = current_time;

        cm->read(cm->now(), measured_period);
        cm->update(cm->now(), measured_period);
        cm->write(cm->now(), measured_period);

        next_iteration_time += period;
        if (use_sim_time)
        {
          cm->get_clock()->sleep_until(current_time + period);
        }
        else
        {
          std::this_thread::sleep_until(next_iteration_time);
        }
      }
    });

  executor->add_node(cm);
  executor->spin();
  cm_thread.join();
  rclcpp::shutdown();
  return 0;
}
```