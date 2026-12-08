本文介绍机器人领域的 SRDF 文件。SRDF 是对机器人的关节、连杆的语义分组（group/group_state/disable_collisions）。

# 一、分组（<group>）
在 SRDF 文件中，通过次顶级标签 <group> 来设定规划组，从而在规划器规划阶段、碰撞检测阶段等，只考虑组内关节、连杆。分组标签 <group> 内部包含 4 类标签，可以任意组合：

```xml
<group name="G">
  <chain base_link="..." tip_link="..."/>  
  <link name="..."/>                       
  <joint name="..."/>                       
  <group name="另一个组"/>               
</group>
```


其中：

- <chain>：指定起点连杆（base_link）和终点连杆（tip_link），链条上所有连杆的父关节都会被自动纳入组内（起点连杆的父关节除外）；
- <link>：指定连杆，该连杆的父关节会被自动纳入组内；
- <joint>：指定关节，该关节的子连杆会被自动纳入组内；
- <group>：引用子组，将另一个已定义好的规划组整体纳入当前组。常用于构建复合组，例如将“左臂”和“右臂”两个组合并成一个“双臂”组；

# 二、预设（<group_state> ）
在 SRDF 文件中，通过次顶级标签 <group_state> 来为某个规划组设定一个组状态，简单理解为为该组中某些关节预设一个位姿 / 关节配置。
需要注意的是：
- 组状态只预设，并不会实际让机器人动；
- 规划器（OMPL 等）本身不依赖它；它是给人用的便捷入口（默认起点、回 home、测试）；

语法如下：
```xml
<group_state name="组状态名" group="组名">
    <joint name="关节名" value="值"/> 
    <!-- ... (可多个) -->
</group_state>
```

其中：
- name：组状态名称。必须在该组内唯一；
- group：组状态所属组。必须是在同一 SRDF 中用 <group> 定义过的组；
- joint：关节名。必须是 URDF 里存在的、且属于该组的关节；
- value：预设值。根据关节类型，evolute/continuous 关节是弧度，prismatic 关节是米；


SRDF → MoveIt 的加载链路：SRDF和URDF文件会被解析为RobotModel，每个<group>解析为JointModelGroup，每个JointModelGroup维护一个映射属性，key为<group_state>名称，value为映射，进一步将关节名映射为对应预设值。

```
URDF (robot_description)                             SRDF (robot_description_semantic)
   link/joint 树                   +          <group> / <group_state> / <disable_collisions>
        │                                                     │
        └──────────────────────────┬──────────────────────────┘
                                   ▼
                       moveit::core::RobotModel
                                   │ 
                                   ▼
                     moveit::core::JointModelGroup
                                   └─ std::map<std::string, std::map<std::string, double>>
```



下面是常见的3种使用方式：

1）RViz：MotionPlanning 面板 → Planning → Goal State 下拉框，会列出这些名字。选中后点 Plan 即可。

2）C++（MoveIt 2）
```c++
moveit::core::RobotState state(robot_model_);
state.setToDefaultValues(robot_model_->getJointModelGroup("left_arm"), "left_home");
// 或者
const moveit::core::RobotStatePtr named = jmg->getNamedState("left_home");
```
3）Python（moveit_commander）
```python
group = moveit_commander.MoveGroupCommander("left_arm")
group.set_named_target("left_home")   # 只设目标，不执行
group.plan()
group.execute()
```

# 三、禁用碰撞检测（<disable_collisions>）
在 SRDF 文件中，通过次顶级标签 <disable_collisions> 定义忽略碰撞检测的连杆，会被解析为允许碰撞矩阵（ACM，Allowed Collision Matrix）：

- 相邻连杆：物理上通过关节连接的两个连杆，其几何模型（如网格）在关节处可能存在轻微重叠，需要豁免，来避免一直报错“自碰撞”；
- 物理上不可能碰撞的连杆：运动范围内不可能碰撞的连杆，如底座和末端执行器，跳过检查可以显著提升规划速度；
- 特定任务场景：例如夹爪抓住物体时，两者必然接触，需要临时或永久地忽略它们之间的碰撞；

语法如下：

```xml
<disable_collisions link1="base_link" link2="shoulder_link" reason="Adjacent"/>
```
其中：

- link1 / link2：指定要豁免碰撞检查的两个连杆名称；
- reason：说明原因，常见的有 Adjacent（相邻）、Never（永不碰撞）等。虽然规范中此属性可选，但为了可维护性，建议始终填写真实原因；

# 附录

```xml
<?xml version="1.0" encoding="UTF-8"?>
<!--This does not replace URDF, and is not an extension of URDF.
    This is a format for representing semantic information about the robot structure.
    A URDF file must exist for this robot as well, where the joints and the links that are referenced are defined
-->
<robot name="dual_ur5e">
    <!--GROUPS: Representation of a set of joints and links. This can be useful for specifying DOF to plan for, defining arms, end effectors, etc-->
    <!--LINKS: When a link is specified, the parent joint of that link (if it exists) is automatically included-->
    <!--JOINTS: When a joint is specified, the child link of that joint (which will always exist) is automatically included-->
    <!--CHAINS: When a chain is specified, all the links along the chain (including endpoints) are included in the group. Additionally, all the joints that are parents to included links are also included. This means that joints along the chain and the parent joint of the base link are included in the group-->
    <!--SUBGROUPS: Groups can also be formed by referencing to already defined group names-->
    <group name="left_arm">
        <chain base_link="ur5e_left_base_link" tip_link="ur5e_left_Gripper"/>
    </group>
    <group name="right_arm">
        <chain base_link="ur5e_right_base_link" tip_link="ur5e_right_Gripper"/>
    </group>
    <group name="dual_arms">
        <group name="left_arm"/>
        <group name="right_arm"/>
    </group>
    <!--GROUP STATES: Purpose: Define a named state for a particular group, in terms of joint values. This is useful to define states like 'folded arms'-->
    <group_state name="left_home" group="left_arm">
        <joint name="ur5e_left_elbow_joint" value="1.749"/>
        <joint name="ur5e_left_shoulder_lift_joint" value="-2.072"/>
        <joint name="ur5e_left_shoulder_pan_joint" value="0"/>
        <joint name="ur5e_left_wrist_1_joint" value="-1.208"/>
        <joint name="ur5e_left_wrist_2_joint" value="-1.46"/>
        <joint name="ur5e_left_wrist_3_joint" value="0.034"/>
    </group_state>
    <group_state name="right_home" group="right_arm">
        <joint name="ur5e_right_elbow_joint" value="-1.769"/>
        <joint name="ur5e_right_shoulder_lift_joint" value="-1.174"/>
        <joint name="ur5e_right_shoulder_pan_joint" value="-3.1429"/>
        <joint name="ur5e_right_wrist_1_joint" value="-1.936"/>
        <joint name="ur5e_right_wrist_2_joint" value="1.585"/>
        <joint name="ur5e_right_wrist_3_joint" value="-3.1589"/>
    </group_state>
    <group_state name="dual_home" group="dual_arms">
        <joint name="ur5e_left_elbow_joint" value="1.749"/>
        <joint name="ur5e_left_shoulder_lift_joint" value="-2.072"/>
        <joint name="ur5e_left_shoulder_pan_joint" value="0"/>
        <joint name="ur5e_left_wrist_1_joint" value="-1.208"/>
        <joint name="ur5e_left_wrist_2_joint" value="-1.46"/>
        <joint name="ur5e_left_wrist_3_joint" value="0.034"/>
        <joint name="ur5e_right_elbow_joint" value="-1.769"/>
        <joint name="ur5e_right_shoulder_lift_joint" value="-1.174"/>
        <joint name="ur5e_right_shoulder_pan_joint" value="-3.143"/>
        <joint name="ur5e_right_wrist_1_joint" value="-1.936"/>
        <joint name="ur5e_right_wrist_2_joint" value="1.585"/>
        <joint name="ur5e_right_wrist_3_joint" value="-3.1589"/>
    </group_state>
    <!--DISABLE COLLISIONS: By default it is assumed that any link of the robot could potentially come into collision with any other link in the robot. This tag disables collision checking between a specified pair of links. -->
    <disable_collisions link1="ur5e_left_Gripper" link2="ur5e_left_wrist_1_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_Gripper" link2="ur5e_left_wrist_2_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_Gripper" link2="ur5e_left_wrist_3_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_left_shoulder_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_base_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_forearm_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_shoulder_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_upper_arm_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_wrist_1_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_wrist_2_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_base_link" link2="ur5e_right_wrist_3_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_forearm_link" link2="ur5e_left_upper_arm_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_forearm_link" link2="ur5e_left_wrist_1_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_forearm_link" link2="ur5e_left_wrist_2_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_forearm_link" link2="ur5e_right_base_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_forearm_link" link2="ur5e_right_shoulder_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_left_upper_arm_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_base_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_forearm_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_shoulder_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_upper_arm_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_wrist_1_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_wrist_2_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_shoulder_link" link2="ur5e_right_wrist_3_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_upper_arm_link" link2="ur5e_right_base_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_upper_arm_link" link2="ur5e_right_shoulder_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_upper_arm_link" link2="ur5e_right_upper_arm_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_wrist_1_link" link2="ur5e_left_wrist_2_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_wrist_1_link" link2="ur5e_left_wrist_3_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_wrist_1_link" link2="ur5e_right_base_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_wrist_1_link" link2="ur5e_right_shoulder_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_wrist_2_link" link2="ur5e_left_wrist_3_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_left_wrist_2_link" link2="ur5e_right_base_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_wrist_3_link" link2="ur5e_right_shoulder_link" reason="Never"/>
    <disable_collisions link1="ur5e_left_wrist_3_link" link2="ur5e_right_wrist_1_link" reason="Never"/>
    <disable_collisions link1="ur5e_right_Gripper" link2="ur5e_right_wrist_1_link" reason="Never"/>
    <disable_collisions link1="ur5e_right_Gripper" link2="ur5e_right_wrist_2_link" reason="Never"/>
    <disable_collisions link1="ur5e_right_Gripper" link2="ur5e_right_wrist_3_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_right_base_link" link2="ur5e_right_shoulder_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_right_forearm_link" link2="ur5e_right_upper_arm_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_right_forearm_link" link2="ur5e_right_wrist_1_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_right_forearm_link" link2="ur5e_right_wrist_2_link" reason="Never"/>
    <disable_collisions link1="ur5e_right_shoulder_link" link2="ur5e_right_upper_arm_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_right_wrist_1_link" link2="ur5e_right_wrist_2_link" reason="Adjacent"/>
    <disable_collisions link1="ur5e_right_wrist_1_link" link2="ur5e_right_wrist_3_link" reason="Never"/>
    <disable_collisions link1="ur5e_right_wrist_2_link" link2="ur5e_right_wrist_3_link" reason="Adjacent"/>
</robot>

```