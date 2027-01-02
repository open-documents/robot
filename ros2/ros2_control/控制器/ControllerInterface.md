

 



# 

# 二、ControllerInterfaceBase
ControllerInterfaceBase是ROS2 Control实时控制框架中控制器部分的基类，提供了ROS2 Control控制器生命周期的大体实现，通过模板模式暴露LifecycleNodeInterface接口给子类来完成实际操作。本章介绍ControllerInterfaceBase中init()等ROS2 Control生命周期方法的流程。



## 2、configure()
![流程图-9](../../../.assets/流程图-9.svg){width=765} 




调用节点的configure()，因为在init()中已经注册on_configure()生命周期回调到LifecycleNode中，所以会调用用户继承ControllerInterfaceBase重写的on_configure()方法。



## 3、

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