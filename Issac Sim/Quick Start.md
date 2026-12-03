| # USD && Stage |  |  |
| --- | --- | --- |
| USD（通用场景描述，Universal Scene Description）是一种通用文件格式，用来描述 3D 场景内容：层级结构、变换（位置/旋转/缩放）、几何体、材质、灯光、相机、物理属性、引用关系等。由 Pixar 开源，现在由 OpenUSD 维护。 |  |  |
| 常见的文件后缀有：.usda（文本）、.usdc（二进制）、.usd（可任一种），还有 layer 叠加机制。 |  |  |
|  |  |  |
| Isaac Sim 中的场景（Stage）即是一棵 USD 场景图（Stage）。在 GUI 中的操作，如拖入机器人、桌子、灯光、刚体，本质上都是往这棵 USD 树中加 prim、改属性。机器人、物理、材质全部最终落到 USD 上；可以理解为，Isaac 是 USD 的编辑器和仿真运行时。 |  |  |
| Isaac Sim 中一个场景可以包含若干 usd。如一个场景 scene.usd 里 reference 了 ur5e.usd，组织关系如下所示： |  |  |
| Root Layer: scene.usd |  |  |
|    ├── /World/...（scene.usd 里的数据） |  |  |
|    └── /World/ur5e ──reference──► ur5e.usd（另一个文件的数据）好处之一是组合（composition） |  |  |
|  |  |  |
|  |  |  |
|  |  |  |
| 操作 | 对当前舞台的影响 |  |
| File → Import → URDF | 替换当前舞台（新建机器人 USD 并打开） |  |
| File → Import → OBJ/FBX | 加到当前舞台 |  |
| File → Open → USD | 替换当前舞台 |  |
| Add → Reference → USD | 加入当前舞台（推荐用这个拼场景） |  |
|  |  |  |
| # Issac Sim 标准流程 |  |  |
| 1. 建项目与舞台 |  |  |
| File → New 选模板（默认带 World / Environment / 灯光），或空舞台自己搭； |  |  |
| 确认 单位（metersPerUnit = 1）和 upAxis = Z； |  |  |
| 确认场景里有且只有一个 PhysicsScene； |  |  |
| 先 Save As 成 .usd，后续所有步骤都存盘。 |  |  |
| 2. 搭环境 |  |  |
| 地面 / 桌面：Create → Physics → Ground Plane，或拖入桌台资产； |  |  |
| 灯光：Distant Light（太阳光）+ 室内补光； |  |  |
| 场景物体：从 Isaac Assets（Window → Browsers → Isaac Sim Assets）拖入仓库货架、箱子、传送带等； |  |  |
| 需要碰撞的东西，在 Property 里 Add → Physics → RigidBodyAPI / ColliderAPI，静态物体用 Static Collider。 |  |  |
| 3. 导入机器人（关键一步） |  |  |
| File → Import 导入 URDF（注意：会替换当前舞台，所以先存盘或按前面的 A 做法）； |  |  |
| 关节名/网格/mesh 路径核对，Base Type = Fixed； |  |  |
| 配关节驱动（Position/Velocity，stiffness/damping）； |  |  |
| File → Save As 存成 robot.usd，把机器人和场景解耦； |  |  |
| 场景里 Add → Reference 引用它。 |  |  |
| 4. 加传感器（按需） |  |  |
| 相机：Create → Sensors → Camera，配 ROS2 Camera Helper 直接出 /image_raw； |  |  |
| 激光雷达 / IMU / 接触传感器同理，都用 Isaac 的 sensor + ROS2 helper 节点。 |  |  |
| 5. 配 ROS 2 桥 |  |  |
| 标准做法是一张 Action Graph 承载所有 ROS 通信： |  |  |
|  |  |  |
|  |  |  |
| OnPlaybackTick ──┬─► ROS2PublishClock        → /clock      （仿真时间） |  |  |
|                  ├─► ROS2PublishJointState    → /joint_states* |  |  |
|                  ├─► ROS2PublishTransformTree → /tf, /tf_static |  |  |
|                  ├─► ROS2SubscribeJointState  → /joint_command*（驱动关节） |  |  |
|                  └─► ROS2Publish*（相机/雷达/IMU…） |  |  |
| ROS2 Context（每张图一个，统一 domain） |  |  |
| 关节名必须与 URDF/ROS 侧完全一致； |  |  |
| Publish Joint State 的 robot 要选对 articulation； |  |  |
| 在启动 Isaac 前 export ROS_DOMAIN_ID=xx，和 ROS 侧一致。 |  |  |
| 6. 运行与验证 |  |  |
| 点 Play（或 Space），先看 physics 是否稳定（机器人不掉、不抖）； |  |  |
| ROS 侧验证： |  |  |
|  |  |  |
| ros2 topic hz /joint_states |  |  |
| ros2 topic echo /tf --once |  |  |
| ros2 topic hz /clock |  |  |
| 用 RViz 看 TF 和模型是否对齐；把 MoveIt 发来的轨迹走一遍。 |  |  |
| 7. 数据采集 / 训练（进阶） |  |  |
| 合成数据：Replicator（omni.replicator）批量渲染带标注的图像； |  |  |
| 强化学习：直接用 Isaac Lab（Isaac Sim 官方 RL 框架，替代旧的 OmniIsaacGymEnvs）； |  |  |
| 批量回放：Python standalone 脚本 + headless 模式跑数千次仿真。 |  |  |
| 8. 工程化（团队协作必做） |  |  |
| 资产分层：robot.usd（机器人）、scene.usd（场景，reference 机器人）、props/*.usd（道具）分文件管理，不要全塞一个 stage； |  |  |
| 脚本化重复操作：把导入/配置写成 Python（omni.graph.core、isaacsim.asset.importer），比手点可靠； |  |  |
| headless 部署：./python.sh my_script.py --headless 用于服务器批量仿真； |  |  |
| 版本管理：USD 文本格式（.usda）适合 git，二进制 .usdc 不适合；大体量资产走内容库（S3/Nucleus）。 |  |  |
|  |  |  |
|  |  |  |
| # 导入URDF |  |  |
|  |  |  |
| 这个对话框是 Isaac Sim 的 URDF 导入选项，逐项说明（并给出你这套双臂机器人的建议值）： |  |  |
|  |  |  |
| 顶部只读信息 |  |  |
| Date Modified / Created by / Modified by / File size —— 文件元信息，不用填。 |  |  |
|  |  |  |
| Options → Model |  |  |
| 字段 | 含义 | 建议 |
| USD Output | 导入结果（USD）存哪。Same as Imported Model (Default) = 与 URDF 同目录同名 .usd；点右侧文件夹图标可指定自定义路径 | 默认即可；想持久保存就指到你确认可写的目录 |
| ROS Package List | 关键项：package:// 路径的解析表，Package 名 → 实际目录。你这行 robot_description → /home/p30042334276/work... 就是用来把 package://robot_description/meshes/... 映射到真实磁盘路径 | 确认右侧路径完整且指向包根目录（即包含 meshes/ 的那层，如 .../src/robot_description，或 install 里的 share 目录）。路径不对 → 导入后机器人没有网格。有多个包时点 Add Row 再加 |
| 注意：如果 Isaac 进程看不到这个宿主机路径（之前在文件浏览器里的路径差异问题），这张表填了也没用，导入会静默丢网格。先确认路径在 Isaac 里可见。 |  |  |
|  |  |  |
| Options → Colliders |  |  |
| 字段 | 含义 | 建议 |
| Collision From Visuals | 用 visual mesh 生成碰撞体（URDF 没有 <collision> 时用） | 勾上。你夹爪 eefv2 大概率只有 visual；不过如果 URDF 自带 collision（meshes/ur5e/collision），也可以不勾、让它用原生的 |
| Allow Self-Collision | 是否开启自碰撞检测 | 一般不勾：MoveIt 侧本来就做碰撞检查，Isaac 再开容易在极限姿态抖动。想测试真实物理碰撞再勾 |
| Options → Options |  |  |
| 字段 | 含义 | 建议 |
| Robot Type | 机器人类型，控制生成的 articulation/驱动方式 | Default 即可 |
| Base Type | 基座处理方式：Source = 按 URDF 原样（base_link 是一个普通 link）；World = 固定到世界坐标（不动）；另有可移动基座选项 | 你的双臂固定在台面上 → 选 World（或导入后再把机器人固定在台面上）；Source 时机器人可能因重力掉落 |
| Merge Mesh | 把同一 link 的多个 mesh 合并成一个（性能优化） | 默认不勾。勾了不影响关节/TF，但单个 link 的碰撞体会变粗；先不勾，帧率有问题再说 |
| Debug Mode | 打印调试信息、可视化碰撞体 | 调试时再开 |
| 操作顺序 |  |  |
| 确认 ROS Package List 的路径正确（这是最容易翻车的一项）； |  |  |
| Collision From Visuals 勾上，Base Type 选 World； |  |  |
| 点右下角 Import； |  |  |
| 导入后检查：Stage 里出现机器人根 prim（/World/ur5e），视口能看到完整网格，右下角显示 Articulation； |  |  |
| 没问题就 File → Save As 存成 .usd。 |  |  |
| 导入成功后，再按前面的方式建 Action Graph（ROS2 Context + OnPlaybackTick + Publish/Subscribe JointState + Publish Transform Tree），并把 Target Prim 指到这台机器人的根 prim。 |  |  |
|  |  |  |
| ## ROS Package List |  |  |
| ROS Package List 是 package:// 路径的解析表，专门解决 URDF 里这种写法： |  |  |
|  |  |  |
|  |  |  |
| <mesh filename="package://robot_description/meshes/eefv2/mesh.obj"/> |  |  |
| 为什么需要它 |  |  |
| package://<包名>/<相对路径> 是 ROS 的约定，靠 ROS 的包索引（ament）解析。但 Isaac Sim 不是 ROS 工作区，它拿到这个字符串不知道该去哪个磁盘目录找。于是导入器给了你一张手填的映射表： |  |  |
|  |  |  |
| Package | Path |  |
| robot_description | /home/p30042334276/.../robot_description |  |
| 规则： |  |  |
|  |  |  |
| Package 列：必须和 URDF 里 package:// 后面的名字完全一致（你这里是 robot_description）； |  |  |
| Path 列：该包的根目录（也就是 package.xml 所在那层，能和 meshes/ 平级），不是 meshes/ 本身，也不是文件； |  |  |
| 一个 URDF 引用了几个包就有几行，用 Add Row 加。 |  |  |
| 填错的后果 |  |  |
| 映射缺失/路径不对 → 导入报 package [xxx] not found，或者不报错但机器人是空壳（只有关节轴线、没有网格），这是最常见的坑。 |  |  |
| 你截图里 Path 显示是 /home/p30042334276/work… 被截断了，务必点开确认完整路径指向的是 robot_description 包根目录。 |  |  |
| 怎么拿到正确路径 |  |  |
|  |  |  |
| ros2 pkg prefix robot_description |  |  |
| # 例如输出 /home/.../install/robot_description |  |  |
| # 那包根目录就是 /home/.../install/robot_description/share/robot_description |  |  |
| 或者直接用源码目录（你 URDF 就在里面，meshes 相对它存在）： |  |  |
|  |  |  |
|  |  |  |
| /home/p30042334276/workspace/robothandling/robothandling/src/robot_description |  |  |
|  |  |  |
| 这两个选项决定导入器怎么给机器人建物理结构（articulation）。 |  |  |
|  |  |  |
| Robot Type（机器人类型预设） |  |  |
| 这是给导入器的“类别提示”，让它按对应类型设置默认的关节驱动/ articulation 根节点行为： |  |  |
|  |  |  |
| 选项 | 适用 |  |
| Default | 不做特殊预设，按 URDF 原样建 articulation |  |
| End Effector | 末端执行器（夹爪、吸盘等工具） |  |
| Manipulator | 固定基座的机械臂（工业臂，你的 UR5e 属于这类） |  |
| Humanoid | 人形 |  |
| Wheeled | 轮式底盘 |  |
| Holonomic | 全向底盘 |  |
| Quadruped | 四足 |  |
| Mobile Manipulators | 底盘 + 机械臂的组合 |  |
| 对你这台双臂 UR5e：选 Default 或 Manipulator 都行（实践上 Default 最稳，因为你的模型是自定义导出的，预设类型主要影响关节驱动的默认参数）。 |  |  |
|  |  |  |
| Base Type（基座类型） |  |  |
| 决定机器人根节点（ur5e_left_base_link 那层）和世界的关系： |  |  |
|  |  |  |
| 选项 | 含义 | 效果 |
| Source | 按 URDF 原样 | 根 link 是普通动态刚体，没有固定在世界里——一按 Play 机器人会因重力掉下去（除非你在场景里另外加固定关节） |
| Fixed | 固定在父坐标系 | 根 link 与 /World（或它挂载的父 prim）刚性绑定，不会掉、不会被推动，但关节照常能动 ✅ |
| Mobile | 可移动基座 | 根 link 能整体平移/旋转（受物理力驱动），适合底盘类机器人 |
| 对你：双臂固定在台面上 → 选 Fixed。 |  |  |
|  |  |  |
|  |  |  |
| Merge Mesh（合并网格） |  |  |
| 把同一个 link 下的多个 mesh 合并成一个。 |  |  |
|  |  |  |
| 勾上：减少 prim 数量和渲染 draw call，大场景/很多零件时提升帧率；代价是每个零件不再独立，后续想单独改某个零件的材质/开关可见性会麻烦。 |  |  |
| 不勾：URDF 里每个 <visual> 各自生成为一个独立 prim，结构清晰、便于排查和单独处理。 |  |  |
| 对你这台机器：URDF 里每个 link 只有一个 <visual>（一个 mesh xacro 标签），所以勾不勾差别不大。建议不勾，保持结构可读。如果导入后发现帧率低（整机几十个零件全在场景里），再考虑勾。 |  |  |
|  |  |  |
| Debug Mode（调试模式） |  |  |
| 打开导入器的详细日志和调试输出： |  |  |
|  |  |  |
| 打印每个 link/joint 的解析结果、每个 mesh 的加载路径； |  |  |
| mesh 找不到、路径解析失败时会给出更明确的信息； |  |  |
| 有时会额外生成碰撞体可视化等调试信息。 |  |  |
| 平时不用勾。如果导入后机器人“没有网格”或者关节不对，重新导入时勾上看日志——这是定位 package:// 路径问题的直接手段。 |  |  |