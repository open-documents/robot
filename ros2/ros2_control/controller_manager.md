本文介绍ROS Control框架的核心组件ControllerManager。本文从ControllerManager构造函数入手。ControllerManager有2个构造函数重载，本文介绍其中一个构造函数，且走其中定义了robot_description的分支。构造函数主要做3件事情：

- 实例化ResourceManager、Executor、Loader、ChainableLoader；
- 初始化ResourceManager；
- 初始化各类Service；



# 初始化ResourceManager
ResourceManager初始化（init_resource_manager(robot_description)）