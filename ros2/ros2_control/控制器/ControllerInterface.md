本文介绍ros2 control实时控制框架中的controller_interface层面（另外一层是hardware_interface）的体系设计，整体继承体系如下：

![controller_interface继承体系](../../.assets/controller_interface继承体系.svg){width=552} 



# 一、生命周期

LifecycleNodeInterface提供生命周期回调方法，包含如下6个方法：

```c++
virtual CallbackReturn on_configure(const State & previous_state);
virtual CallbackReturn on_activate(const State & previous_state);
virtual CallbackReturn on_deactivate(const State & previous_state);
virtual CallbackReturn on_cleanup(const State & previous_state);
virtual CallbackReturn on_error(const State & previous_state);
virtual CallbackReturn on_shutdown(const State & previous_state);
```

ControllerInterfaceBase和LifecycleNode都继承LifecycleNodeInterface，来提供生命周期回调。两者区别如下：

- LifecycleNode：ROS提供，非ROS2 Control提供，作为状态机，通过trigger_transition()若干重载方法触发生命周期转换，提供configure()、active()等生命周期变换方法，内部调用LifecycleNodeInterface接口方法，LifecycleNode对LifecycleNodeInterface的默认实现都是空操作；
- ControllerInterfaceBase：ROS2 Control提供，虽然也包含configure()、active()等方法，但是更多是ROS2 Control生命周期方法， 而非Node节点生命周期方法；

# 二、ControllerInterfaceBase
ControllerInterfaceBase是ROS2 Control实时控制框架中控制器部分的基类，提供了ROS2 Control控制器生命周期的大体实现，通过模板模式暴露LifecycleNodeInterface接口给子类来完成实际操作。本章介绍ControllerInterfaceBase中init()等ROS2 Control生命周期方法的流程。

## 1、init()

![ControllerInterfaceBase的init()方法](<../../.assets/ControllerInterfaceBase的init()方法.svg>){width=1078} 

1）创建LifecycleNode

ControllerInterfaceBase中维护了一个LifecycleNode属性，该属性负责ROS2生命周期节点基建部分，即状态机，从而与控制器逻辑解耦。下面是ControllerInterfaceBase::init()中实例化LifecycleNode的代码：

```
node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
  controller_name,      // 节点名 = 控制器名
  namespace_,           // 来自 ControllerManager 的命名空间
  node_options,         // CM 传入的 NodeOptions
  false                 // enable_communication_interface = false, 禁用LifecycleNode暴露变更状态的各类Service
);               
```
2）把控制器回调注册到状态机

创建节点后，init() 调用 LifecycleNode::register_on_*，将ControllerInterfaceBase的生命周期回调虚函数绑定到LifecycleNode，来覆盖LifecycleNode中的生命周期回调默认空操作，进而ControllerManager调用LifecycleNode的状态变更代码（如configure），内部会调用用户注册的生命周期回调。注册的回调包含：

```
node_->register_on_configure(std::bind(&LifecycleNodeInterface::on_configure, this, _1));
node_->register_on_cleanup(std::bind(&LifecycleNodeInterface::on_cleanup, this, _1));
node_->register_on_activate(std::bind(&LifecycleNodeInterface::on_activate, this, _1));
node_->register_on_deactivate(std::bind(&LifecycleNodeInterface::on_deactivate, this, _1));
node_->register_on_shutdown(std::bind(&LifecycleNodeInterface::on_shutdown, this, _1));
node_->register_on_error(std::bind(&LifecycleNodeInterface::on_error, this, _1));
```

3）处理 update_rate 参数：获取节点中的update_rate参数，其中会进行整型类型判断，并将其维护到内部的update_rate_属性中。
4）调用控制器的 on_init()：最后，会调用控制器的on_init()方法。

综上，后续调用节点_node的configure()等方法时，会调用用户继承ControllerInterfaceBase重写的on_*方法。

## 2、configure()
![流程图-9](../../../.assets/流程图-9.svg){width=1033} 





```
virtual InterfaceConfiguration command_interface_configuration()                               // 
virtual InterfaceConfiguration state_interface_configuration()                                 
virtual std::vector<hardware_interface::CommandInterface> export_reference_interfaces()          

void assign_interfaces(
  std::vector<hardware_interface::LoanedCommandInterface> && command_interfaces,
  std::vector<hardware_interface::LoanedStateInterface> && state_interfaces
);
void release_interfaces()

// 生命周期方法
virtual return_type init(
  const std::string & controller_name, 
  const std::string & namespace_ = "",
  const rclcpp::NodeOptions & node_options = rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true)
);
virtual CallbackReturn on_init() = 0
const rclcpp_lifecycle::State & configure();
virtual return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) = 0;
```
 ControllerInterfaceBase包含下面的重要属性：
 ```
// protected 属性
std::vector<hardware_interface::LoanedCommandInterface> command_interfaces_;
std::vector<hardware_interface::LoanedStateInterface> state_interfaces_;
unsigned int update_rate_ = 0;

```