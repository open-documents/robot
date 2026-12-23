本文介绍ros2 control实时控制框架中的controller_interface层面（另外一层是hardware_interface）的体系设计，整体继承体系如下：

![controller_interface继承体系](../../.assets/controller_interface继承体系.svg) 

# ControllerInterfaceBase
ControllerInterfaceBase包含下面的重要方法：

```
virtual InterfaceConfiguration command_interface_configuration()                               // 
virtual InterfaceConfiguration state_interface_configuration()                                 
virtual std::vector<hardware_interface::CommandInterface> export_reference_interfaces()          

void assign_interfaces(
  std::vector<hardware_interface::LoanedCommandInterface> && command_interfaces,
  std::vector<hardware_interface::LoanedStateInterface> && state_interfaces
);
void release_interfaces()


```
 ControllerInterfaceBase包含下面的重要属性：
 ```
// protected 属性
std::vector<hardware_interface::LoanedCommandInterface> command_interfaces_;
std::vector<hardware_interface::LoanedStateInterface> state_interfaces_;
unsigned int update_rate_ = 0;
// private 属性
std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
```