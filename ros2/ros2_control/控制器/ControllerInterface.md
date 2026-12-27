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

ControllerInterfaceBase和LifecycleNode都继承LifecycleNodeInterface，来提供生命周期回调。另外，

```
  RCLCPP_LIFECYCLE_PUBLIC
  const State &
  configure();
RCLCPP_LIFECYCLE_PUBLIC const State &
 shutdown();
```

# 二、ControllerInterfaceBase
ControllerInterfaceBase





1、init()

![ControllerInterfaceBase的init()方法](<../../.assets/ControllerInterfaceBase的init()方法.svg>){width=1078} 

其中：



```c++
// private 属性
std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;

```



2、

```c++

```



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