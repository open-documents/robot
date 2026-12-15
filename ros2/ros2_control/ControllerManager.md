本文介绍ROS Control框架的核心组件ControllerManager。本文从ControllerManager构造函数入手。ControllerManager有2个构造函数重载，本文介绍其中一个构造函数，且走其中定义了robot_description的分支。构造函数主要做3件事情：

- 实例化ResourceManager、Executor、Loader、ChainableLoader；
- 初始化ResourceManager；
- 初始化各类Service；



# 一、初始化ResourceManager
初始化ResourceManager做下面5件事情。

## 1、URDF解析与硬件信息提取

解析URDF中所有<ros2_control>标签，每个标签转换为HardwareInfo结构体。具体而言，每个<ros2_control>标签的name属性作为硬件组件标识，type属性决定组件类别（system、actuator 或 sensor）。标签内部的<hardware><plugin>指定要加载的插件名，<joint>、<sensor>、<gpio> 子标签则定义了该硬件将导出哪些状态接口（state_interface）和命令接口（command_interface）。

下面是一个简单例子：

```xml
<ros2_control name="MyRobotSystem" type="system">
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



## 2、pluginlib 动态加载

根据解析出的插件名，ResourceManager 通过pluginlib从已注册的插件库中创建对应的硬件接口实例。硬件组件本质上是继承自 SystemInterface、ActuatorInterface 或 SensorInterface 的 C++ 类，以 pluginlib 插件形式导出。硬件组件通过pluginlib以共享库形式动态加载，注册涉及三个环节：

1）C++ 源码中的宏导出：在硬件类的 .cpp 文件末尾（命名空间关闭之后），使用 PLUGINLIB_EXPORT_CLASS 宏。其中，第二个参数根据硬件类型选择SystemInterface、ActuatorInterface或SensorInterface。

```c++
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  my_robot_hardware::MyRobotSystem,      // 具体硬件类
  hardware_interface::SystemInterface    // 基类
)
```
2）XML 插件描述文件：在包中创建`<my_hardware_interface_package>.xml`，声明库路径与类名：

```xml
<library path="my_robot_hardware">
  <class name="my_robot_hardware/MyRobotSystem"
         type="my_robot_hardware::MyRobotSystem"
         base_class_type="hardware_interface::SystemInterface">
    <description>My robot system hardware interface</description>
  </class>
</library>
```
name 属性即 URDF 中 <plugin> 标签引用的插件名，type 必须与 PLUGINLIB_EXPORT_CLASS 的第一个参数一致。

（3）CMake 导出插件描述

在 CMakeLists.txt 中，将 XML 文件导出给 hardware_interface 包：

cmake
pluginlib_export_plugin_description_file(
  hardware_interface
  my_robot_hardware.xml
)
同时需要 find_package(pluginlib REQUIRED) 并在 ament_target_dependencies 中加入 pluginlib。

完成上述步骤并编译安装后，ResourceManager 通过 pluginlib::ClassLoader 按 hardware_plugin_name 查找并实例化对应硬件类。



3）

 



# 附录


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