# Hello-Robot 学习打卡记录

这里记录 Hello-Robot 课程的学习打卡，包括实验截图、学习笔记，以及 G2 机器人结构与控制方法简述。

| 打卡 | 章节 | 主题 | 日期 |
| --- | --- | --- | --- |
| 第一次打卡 | 第 1、2、4、5 章 | Isaac Sim 基本使用、移动底盘与机械臂控制 | 2026-12-23 |
| 第二次打卡 | 第 7、8 章 | 视觉感知算法、双雷达点云建图 | 2026-12-23 |
| 第三次打卡 | 第 10、11 章 | 移动底盘规划、机械臂规划 | 2026-12-24 |
| 第四次打卡 | 第 13、14 章 | VLM 接入与 Prompt 工程、π0.5 VLA 部署 | 2026-12-28 |

- 教程：[Hello-Robot 教程](https://datawhalechina.github.io/hello-robot/) ｜ [项目源码](https://github.com/datawhalechina/hello-robot)
- 环境：算力自由 gpufree（Datawhale-hello-robot 镜像），NVIDIA RTX 4090 24GB，Isaac Sim 5.0.0，Isaac Lab 2.2.1，ROS 2 Humble

---

## 第一次打卡：第 1、2、4、5 章

### 一、学习内容概览

| 章节 | 内容 | 完成情况 |
| --- | --- | --- |
| 第 1 章 | Isaac Sim / Isaac Lab 环境配置与安装 | 镜像已预装环境，验证了驱动、Isaac Sim 和 Isaac Lab 的启动命令，无需重复安装 |
| 第 2 章 | Isaac Sim 基本使用 | 用 GUI 搭建双轮小车：刚体、碰撞、旋转关节、Angular Drive、Articulation Root、Joint Velocity 控制器；完成 UR10e 机械臂的 Lula 配置与官方示例 |
| 第 4 章 | 移动底盘运动学与控制 | 学习 G2 四轮独立转向底盘的正/逆运动学、里程计、转向优化、轮速缩放与二维位姿控制，运行速度控制与航点控制示例 |
| 第 5 章 | 机械臂运动学与关节控制 | 学习 G2 双七自由度机械臂的关节控制、正运动学、几何 Jacobian、阻尼最小二乘逆运动学、轨迹与关节 PD 控制，运行关节/末端目标控制示例 |

### 二、实验截图

#### 图 1：UR10e 目标跟随示例

![UR10e 目标跟随示例](images/01-ur10e-follow-target.jpg)

机械臂末端在控制器的驱动下向目标位置移动，是第 2 章 Isaac Sim 机械臂示例的一部分。

#### 图 2：UR10e 目标跟随（目标方块与坐标系）

![UR10e 目标跟随与目标方块](images/02-ur10e-ik-target.jpg)

画面中红色方块为目标，坐标轴显示末端/目标的参考坐标系；通过移动目标方块可以观察机械臂的跟随效果。

#### 图 3：UR10e 抓取放置示例

![UR10e 抓取蓝色方块](images/03-ur10e-pick-and-place.jpg)

`pick_up_example.py` 示例：机械臂通过夹爪夹起蓝色方块并搬运到目标位置，演示了从“能跟到目标”到“能操作物体”的完整流程。

#### 图 4：G2 机器人仿真模型

![G2 机器人模型](images/04-g2-robot.jpg)

第 4、5 章使用的 G2 机器人：轮式移动底盘、躯干与头部、双臂及夹爪。

### 三、G2 机器人结构简述

G2 是一台**轮式人形机器人**，仿真模型位于 `assets/robot/G2_omnipicker/robot.usda`，主要由以下部分组成：

- **移动底盘**：四轮独立转向（Swerve Drive）结构，包含 **4 个转向关节 + 4 个驱动关节**。每个轮子既可以改变朝向（转向），也可以独立转动（前进/后退），因此底盘可以前进、横移、原地旋转和斜向移动。
- **躯干与头部**：连接底盘与双臂；模型还包含相机等感知设备（后续章节会使用多路相机、雷达等）。
- **双臂**：左右各一条 **7 自由度（7-DOF）机械臂**，每条手臂由 7 个旋转关节串联组成，末端安装夹爪作为末端执行器；左右臂镜像安装。
- **传感器与夹爪**：头部相机、夹爪相机以及后续章节使用的双雷达等，为感知、建图、规划与具身智能任务提供观测。

整体上，G2 可以拆成两套运动子系统来理解：**底盘的 8 个关节**负责整机在平面内的移动，**双臂共 14 个关节**负责末端操作。

### 四、控制方法简述

#### 1. 底盘控制（第 4 章）

- **位姿与速度描述**：机器人平面位姿为 `p = [x, y, ψ]^T`，其中 `ψ` 为航向角（弧度）；底盘速度指令为 `[vx, vy, ωz]^T`，分别表示前向速度、左向横移速度和绕竖直轴旋转的角速度，均定义在**底盘坐标系**下。
- **逆运动学**：给定 `(vx, vy, ωz)`，计算四个轮子的转向角和驱动轮转速。每个轮子都包含转向关节和驱动关节，因此需要把底盘整体速度分解到各个轮子的位置和朝向上。
- **转向优化与轮速缩放**：对转向角做最短路径处理（必要时翻转 180° 并反向驱动轮速）；当某个轮速超过电机上限时，对所有轮速做**统一缩放**，而不是把单个轮子截断，以保持运动方向正确。
- **正运动学 / 里程计**：由四个轮子的实际状态用最小二乘法估计底盘速度，积分得到位姿。
- **闭环位姿控制**：先把目标位姿从世界坐标系变换到底盘坐标系；在航点控制中用二维比例控制器把位置和航向误差转为 `(vx, vy, ωz)`，反复执行直到到达目标。

#### 2. 机械臂控制（第 5 章）

- **关节空间与任务空间**：关节空间直接控制 7 个关节角；任务空间则给出末端执行器的目标位置（及姿态），需要通过逆运动学换算成关节角。
- **正运动学（FK）**：给定 7 个关节角，计算夹爪末端在基座坐标系中的位置和姿态。
- **几何 Jacobian 与 DLS-IK**：用几何 Jacobian 描述末端速度与关节速度的关系；用阻尼最小二乘逆运动学  
  `Δq = Jᵀ(JJᵀ + λ²I)⁻¹e`  
  迭代求解关节增量，并通过步长限制和零空间居中保证稳定与安全。
- **轨迹与关节控制**：采用三次时间缩放轨迹把关节目标平滑化，再用关节 PD 控制（`Kp`、`Kd`）驱动关节跟随目标；双臂控制时保持同步与镜像对称。

#### 3. 整体控制流程

在 Isaac Sim 中，所有运动最终都落到 **Articulation** 的关节指令上：每个仿真循环先读取机器人状态（关节位置、速度、底盘位姿），控制器根据误差计算目标，再通过 `ArticulationAction` 或关节接口下发目标位置/速度，由 `World.step()` 推进物理仿真。底盘与机械臂可以各自独立控制，也可以在后续章节中组合成移动抓取（第 6 章）和更完整的自主任务。

---

## 第二次打卡：第 7、8 章

- **学习内容**：第 7 章 视觉感知算法；第 8 章 双雷达与二维/三维建图
- **学习目标**：理解机器人的基本感知能力构成、视觉图像处理与 YOLO 算法、雷达点云处理与建图原理
- **打卡提交**：G2 机器人的 YOLO 检测结果、2D 建图结果（均来自 Isaac Sim 实验运行）

### 一、学习笔记

#### 1. 机器人的基本感知能力构成

机器人的感知能力可以概括为“**传感器采集 → 感知算法处理 → 输出结构化结果 → 供导航/操作/决策使用**”：

- **视觉**：由相机采集 RGB 图像，通过图像处理、目标检测、语义分割得到目标类别、位置和像素区域；
- **雷达**：由激光雷达采集三维点云，用于检测障碍物、构建地图和定位；
- **里程计**：根据轮子/底盘的运动估计机器人位姿变化，用于把不同时刻的观测拼到同一个地图坐标系中（实际中会存在累积漂移）。

第 7 章处理的是“**看到什么**”（图像/目标），第 8 章处理的是“**周围环境是什么样**”（点云/地图），两者都是后续导航与操作的基础。

#### 2. 第 7 章：视觉感知算法

- **OpenCV 图像基础**：读取图像、颜色空间转换（BGR/灰度/HSV）、滤波去噪、阈值分割、Canny 边缘检测等。这些操作是后续检测和分割的基础，用来从像素中提取颜色、边缘、轮廓等信息。
- **YOLO 目标检测**：YOLO 是单阶段目标检测算法，直接对图像预测目标的**类别、置信度和边界框**，再通过非极大值抑制（NMS）去除重复框。在 G2 仿真中，将相机图像送入 YOLO 后，程序逐帧输出检测结果并保存标注图像；本次运行日志中可以看到 `[YOLO] frame=... count=... classes=[...]`，检测到的类别包括 `suitcase`、`book` 等。
- **语义分割**：与检测给出边界框不同，语义分割为每个像素分配类别，输出掩膜；示例中既提供 YOLO 分割，也提供传统颜色阈值分割用于对比学习。
- **实验**：运行 `code/code_chapter7/demo_yolo_detection.py`（默认 `--scene warehouse --max-frames 900`），检测窗口标题为 `Chapter 7 - YOLO Detection`，结果图像默认保存到 `outputs/chapter7/yolo_detection.jpg`。

#### 3. 第 8 章：双雷达点云建图

- **G2 的双雷达**：G2 配备双 OS1 激光雷达，两路雷达同时扫描周围环境，输出三维点云。终端日志中可以看到两路雷达各自的首帧有效点云（约 10 万点/帧），说明数据链路正常。
- **点云处理**：对点云做体素降采样等处理以控制计算量，再根据机器人位姿把各帧点云变换到统一的世界坐标系中逐步拼接。
- **里程计与漂移**：建图时使用机器人里程计提供位姿，但里程计会有系统漂移，长时间运行会导致地图累积误差；因此示例中加入了**回环检测与位姿图优化**（终端输出“回环优化：开启”），用来减小漂移、让地图闭合。
- **二维/三维地图**：
  - **2D 占据栅格地图**：把环境离散成网格，记录每个格子“被占用 / 空闲 / 未知”，适合后续导航使用；
  - **3D 点云地图**：保留高度信息，能表达三维结构，适合观察完整环境。
- **实验**：运行 `code/code_chapter8/demo_2d_mapping.py --max-frames 1560`，终端显示模式为“2D 占据栅格地图”、里程计为“带系统漂移”、回环优化开启，输出前缀为 `/root/hello-robot/outputs/chapter8/g2_dual_lidar_2d_map`。

### 二、实验截图

#### 图 5：第 7 章 G2 YOLO 目标检测结果

![第 7 章 YOLO 检测结果](images/05-chapter7-yolo-detection.png)

Isaac Sim 中运行 `Chapter 7 - YOLO Detection` 示例：左侧为仿真场景，右侧为检测结果窗口，终端逐帧输出检测到的目标类别与数量（如 `suitcase`、`book`）。

#### 图 6：第 8 章 G2 双雷达 2D 建图运行结果

![第 8 章双雷达 2D 建图](images/06-chapter8-dual-lidar-2d-mapping.png)

运行 `demo_2d_mapping.py` 时的画面：终端显示“G2 双 OS1 点云建图”“2D 占据栅格地图”“里程计：带系统漂移”“回环优化：开启”，并输出双雷达首帧点云数量及地图保存路径；仿真窗口中为 G2 与房间场景。

#### 图 7：G2 机器人在房间场景中

![G2 机器人在房间场景中](images/07-g2-room-scene.png)

第 7、8 章实验使用的 G2 机器人与室内房间仿真场景。

### 三、实验运行与输出

在服务器桌面终端中按《使用指南》运行：

```bash
cd /root/hello-robot
source env.sh

# 第 7 章：YOLO 目标检测
/root/isaacsim/python.sh code/code_chapter7/demo_yolo_detection.py --scene warehouse --max-frames 900

# 第 8 章：双雷达二维建图
/root/isaacsim/python.sh code/code_chapter8/demo_2d_mapping.py --max-frames 1560
```

- 第 7 章检测结果保存到 `outputs/chapter7/yolo_detection.jpg`。
- 第 8 章 2D 建图结果保存到 `outputs/chapter8/g2_dual_lidar_2d_map*`（包含栅格地图及 ROS 地图配置）；可在另一个终端运行 `bash code/code_chapter8/run_rviz.sh` 在 RViz 中查看地图、轨迹和雷达点云。
- 第 8 章也支持 3D 建图：`code/code_chapter8/demo_3d_mapping.py --max-frames 1560`，结果前缀为 `outputs/chapter8/g2_dual_lidar_3d_map`。

---

## 第三次打卡：第 10、11 章

- **学习内容**：第 10 章 移动底盘规划基础与 Nav2 框架；第 11 章 机械臂规划基础与 MoveIt 2 框架
- **本次实验**：完成基础教学实验 `code_chapter10_1`（教学导航）与 `code_chapter11_1`（机械臂规划抓取）；Nav2 / MoveIt 2 框架按学习进度选择性了解
- **理解重点**：全局规划、局部规划与轨迹优化跟踪的完整流程；机械臂规划与底盘移动规划的异同

### 一、学习笔记

#### 1. 第 10 章：移动底盘规划

移动底盘导航是一个**闭环系统**，而不仅仅是一条从起点到终点的路径：

`定位（位姿） → 地图/代价地图 → 全局路径规划 → 路径优化 → 局部规划 → 轨迹跟踪 → 安全监控/恢复 → 底盘执行`

- **地图与代价地图**：用占据栅格表示环境（每个栅格为占据/空闲/未知），按“机器人半径 + 安全余量”对障碍物做膨胀，得到代价地图，避免机器人把自身当成没有体积的点。
- **全局规划**：在栅格地图上用 Dijkstra / A*（可加权重、Octile 启发函数）搜索从起点到目标的无碰撞路径，决定“大方向怎么走”。
- **路径优化**：对全局路径做视线捷径化、Chaikin 平滑、等距重采样和航向生成，使路径更短、更平滑、更适合底盘跟踪。
- **局部规划与动态障碍**：把实时障碍（如蓝色移动方块）融合进局部地图，在必要时用局部 A* 生成短距离绕行路径并再次优化。
- **轨迹跟踪**：根据当前位姿与路径的误差，用前视跟踪器计算底盘速度指令 `(vx, vy, ωz)`，交给第 4 章的 G2 底盘控制器执行。
- **安全与恢复**：持续做碰撞监控和进度检查；卡住或路径失效时停止、重新规划或执行恢复行为。
- **实验**：`code/code_chapter10_1/demo_navigation.py` 完成从起点绕开静态障碍和移动障碍到达目标；配合 `run_rviz.sh` 在 RViz 中查看地图、障碍、机器人位姿和路径。`code_chapter10_2` 则把同样的职责映射到 ROS 2 Nav2（行为树、规划器、控制器、恢复行为等）标准框架，本次作为选学内容了解。

#### 2. 第 11 章：机械臂规划

第 5 章的 IK 只回答“**终点关节角是什么**”，而运动规划要回答“**怎样从当前关节状态安全地走到终点**”。

- **为什么 IK 成功 ≠ 规划成功**：即使起点和终点都无碰撞，关节从起点到终点同时插值时，前臂、肘部仍可能在中间扫过桌面、黄色阻挡物或自身连杆；而且末端轨迹不一定是工作空间直线。
- **构型空间与碰撞模型**：机械臂规划在 **7 维关节空间（C 空间）** 中进行，要检查连杆与环境的碰撞以及自碰撞，并满足关节限位。示例中使用胶囊—AABB 等碰撞模型和边插值采样来检查整段运动是否碰撞。
- **路径规划算法**：在 C 空间中用 RRT、RRT-Connect、PRM、RRT* 等采样式方法搜索无碰撞关节路径；相比底盘的二维栅格搜索，维度更高、碰撞检查更复杂。
- **路径 → 轨迹**：规划得到的只是“关节经过哪些位置”的路径；还需要做捷径优化/局部修复，再做**时间参数化**（如 smoothstep），得到带时间、速度、加速度约束的轨迹，最后通过关节轨迹跟踪控制器执行。
- **实验**：`code/code_chapter11_1/demo_pick_red.py` 让 G2 右臂绕开黄色阻挡物，到达红色物体上方并完成抓取；配合 `run_rviz.sh` 在 RViz 中查看 `Chapter11 Planning` 的 3D 障碍地图、路径和机械臂状态。`code_chapter11_2` 则是 MoveIt 2 的标准工程实现（Planning Scene、OMPL、KDL、轨迹执行等），本次作为选学内容了解。

#### 3. 机械臂规划与底盘移动规划的异同（打卡重点）

**相同点**：两者都不是“算一条路径就结束”，都需要地图/环境表示和碰撞检查，都包含“**全局搜索 → 路径优化 → 轨迹生成/跟踪 → 闭环反馈与失败处理**”的链路；都区分较慢的规划层和较快的控制层；规划结果都要交给底层控制器执行，并持续根据实际状态调整。

**不同点**：

| 对比项 | 移动底盘规划（第 10 章） | 机械臂规划（第 11 章） |
| --- | --- | --- |
| 状态/构型空间 | 平面位姿 `(x, y, ψ)`，搜索空间是 **2D 平面** | 7 个关节角 `(q1…q7)`，搜索空间是 **7 维关节空间（C 空间）** |
| 目标形式 | 二维目标位姿 `(x, y, yaw)` | 末端目标位姿 → IK 得到关节目标；还要满足抓取等约束 |
| 环境与碰撞模型 | 2D 占据栅格/代价地图；障碍物按机器人半径膨胀；处理动态障碍 | 3D 障碍地图（深度相机/点云/OctoMap、体素）+ **自碰撞** + 关节限位；碰撞检查在三维空间进行 |
| 典型规划算法 | Dijkstra / A* / 加权 A* 在栅格上搜索；局部 A* 处理动态障碍 | RRT / RRT-Connect / PRM / RRT* 等采样式规划（MoveIt 中用 OMPL） |
| 运动学难点 | 非完整/全向约束、机器人尺寸、路径平滑与航向 | 高维关节空间、奇异位形、关节限位、末端姿态约束、自碰撞 |
| 执行控制 | 跟踪路径得到 `(vx, vy, ωz)`，交给四轮转向底盘控制器，频率较高 | 跟踪关节轨迹（位置/速度/加速度），通过关节 PD/轨迹控制器执行，需持续检查误差 |
| 动态性与重规划 | 动态障碍随时出现，需要持续局部规划、卡住时恢复 | 通常以静态环境为主，规划完成后执行；环境或目标变化时重新检查/规划 |
| 规划频率 | 全局规划在收到目标或恢复时重算；局部规划高频运行 | 规划在动作前完成，执行阶段以轨迹跟踪为主（规划与执行分离更明显） |

一句话概括：**底盘规划是在二维工作空间里找一条能走的安全路线，机械臂规划是在七维关节空间里找一条不撞环境也不撞自己的关节路径；前者更强调动态避障与路径跟踪，后者更强调高维搜索、碰撞检查、关节限位与轨迹平滑。**

### 二、RViz 截图

#### 图 8：第 10 章 移动底盘规划 RViz 截图

![第 10 章移动底盘规划 RViz](images/08-chapter10-rviz-navigation-planning.png)

RViz 中显示 2D 占据栅格地图、障碍物、机器人位姿、规划路径与目标点，对应 `code_chapter10_1` 教学导航示例。

#### 图 9：第 11 章 机械臂规划 RViz 截图

![第 11 章机械臂规划 RViz](images/09-chapter11-rviz-arm-planning.png)

RViz 中显示 `Chapter11 Planning` 的 3D 障碍地图（蓝色体素）及规划结果/机械臂环境，对应 `code_chapter11_1` 机械臂绕障抓取示例。

#### 图 10：第 10 章 移动底盘规划 Isaac Sim 场景

![第 10 章移动底盘规划场景](images/10-chapter10-navigation-scene.png)

G2 在房间中，场景包含静态障碍物和蓝色动态障碍方块，用于移动底盘全局/局部规划实验。

#### 图 11：第 11 章 机械臂规划 Isaac Sim 场景

![第 11 章机械臂规划场景](images/11-chapter11-arm-planning-scene.png)

G2 位于桌前，桌上有红、绿、蓝物体和黄色阻挡物；右臂需要绕开阻挡物抓取红色物体。

### 三、实验运行命令

```bash
cd /root/hello-robot
source env.sh

# 第 10 章：教学导航（终端 1）
/root/isaacsim/python.sh code/code_chapter10_1/demo_navigation.py
# 终端 2：RViz 显示地图、障碍、路径
bash code/code_chapter10_1/run_rviz.sh

# 第 11 章：机械臂规划抓取（终端 1）
/root/isaacsim/python.sh code/code_chapter11_1/demo_pick_red.py
# 终端 2：RViz 显示规划场景和路径
bash code/code_chapter11_1/run_rviz.sh
```

Nav2（`code_chapter10_2`）与 MoveIt 2（`code_chapter11_2`）为可选学习内容，本次验收完成的是 `code_chapter10_1` 和 `code_chapter11_1` 两个基础教学实验。

---

## 第四次打卡：第 13、14 章

- **日期**：2026-12-28
- **学习内容**：第 13 章 VLM 接入与 Prompt 工程；第 14 章 视觉语言动作模型部署
- **学习目标**：了解大语言模型训练流程；理解图像与文本嵌入方法与过程；部署 Qwen3-VL 完成 Prompt 任务；理解 VLM 与 VLA 的区别及 VLA 基本结构；学习机械臂数据采集、数据格式交换与微调流程
- **本次实操**：
  - 第 13 章：本地部署 `Qwen3-VL-4B-Instruct`，完成“请导航到蓝色物体”的 Prompt 决策与 Nav2 语义导航闭环，运行成功；
  - 第 14 章：部署 π0.5 成品策略，在 Isaac Sim 中完成红色物块入盒闭环推理，第 56 次重规划后成功；**打卡要求的 π0.5 运行成功 GIF 见图 13**。

### 一、学习笔记

#### 1. 大语言模型的训练流程

大语言模型的核心训练目标是**自回归的“预测下一个 token”**：给定前文，模型输出下一个 token 的概率分布；训练时用真实文本的下一 token 计算交叉熵损失，再通过 Transformer、反向传播和梯度下降不断调整参数。

| 阶段 | 数据 | 训练目标 | 解决的问题 |
| --- | --- | --- | --- |
| 预训练 Pre-training | 海量文本/图文语料 | 预测下一个 token，最小化交叉熵 | 学习语言、常识和通用表示，得到 Base 模型 |
| 指令微调 SFT | “指令—回答”样本（system/user/assistant） | 在回答部分继续做下一 token 预测 | 让模型学会按指令回答，而不只是续写网页 |
| 偏好对齐 Alignment | 人类/模型偏好数据 | RLHF、DPO 等 | 让回答更有帮助、更安全、更符合人类偏好 |

- 预训练是完全自监督的，文本本身就提供了下一 token 的标签；当数据和模型规模足够大时，为了预测得更准，模型会逐渐学到语法、事实关联和常见推理模式。
- 指令微调让模型学会任务格式和对话角色；推理对齐（RLHF/DPO）进一步调整回答风格与安全性，但**对齐不能消除所有幻觉**。
- 推理时权重不再更新：模型根据 Prompt 逐个采样生成 token；Prompt 只影响当前上下文，不是重新训练。

#### 2. 图像与文本嵌入方法与过程

VLM 把图像和文字放进同一个序列里：

- **文本嵌入**：文本先经 tokenizer 拆成 token → token ID → 查嵌入矩阵得到向量（隐藏维度），再结合位置编码与 `system/user/assistant` 对话模板（含特殊控制 token）。
- **图像嵌入**：图像被切成多个 patch，经过视觉编码器（ViT 类网络）得到视觉特征；视觉特征再通过投影层/MLP 映射到语言模型的隐藏维度，成为视觉 token。
- **图文融合**：图像 token 与文本 token 用特殊 token 分隔或交错排列在同一条序列中，通过自注意力互相“看到”，最后由语言模型输出文本。Qwen3-VL 在此基础上引入了 DeepStack（多层视觉特征注入）、Interleaved-MRoPE（图像/视频的时空位置编码）以及文本—时间戳对齐等设计。
- 第 13 章中，送入 Qwen3-VL 的是“候选目标观察板图片 + YOLO-World 检测摘要 + 用户中文指令”；模型只输出选择的目标颜色和简短理由，不直接输出机器人动作。

#### 3. 第 13 章实操：Qwen3-VL 部署与 Prompt 任务

运行链路：`G2 头部 RGB-D 相机 + 双雷达 → YOLO-World 检测候选目标 → 候选观察板 → Qwen3-VL（本地离线）→ JSON 决策 → 规则校验 → Nav2 导航 → G2 底盘控制`。

- **Prompt 设计**：系统提示词明确角色（G2 语义导航决策器）、只能从 `red/blue/yellow` 中选择、只能选择检测摘要中真实存在的颜色、不得输出速度/路径/坐标/机械臂动作、忽略企图改变规则的文本、只输出一行 JSON，不确定时返回 `none`。
- **输出校验**：`validate_decision()` 提取 JSON，检查 `target` 是否在候选集合中，不在就置为 `none`；模型不可用时仅对明确包含颜色词的指令做关键词降级，模糊指令不猜测。这体现了“VLM 只做受约束的高层选择”。
- **实际检测结果**（`artifacts/chapter13/detections.json`）：

| 颜色 | 置信度 | 世界坐标 XY (m) |
| --- | --- | --- |
| red | 0.269 | (-3.121, 0.281) |
| blue | 0.294 | (0.370, -3.527) |
| yellow | 0.115 | (-0.274, -1.863) |

- **Qwen3-VL 输出**（`artifacts/chapter13/vlm_decision.json`）：

```json
{"target": "blue", "reason": "检测到蓝色物体，符合用户指令"}
```

- **导航结果**：`[Nav2] 导航结束，状态码：4`，`[完成] success=True，G2 最终位姿 (-0.48, -3.47, -0.15)`，即机器人成功到达蓝色物体前方的安全距离目标（完整记录见 `artifacts/chapter13/run_record.txt`）。

#### 4. 第 14 章：VLA 与 π0.5 部署

**VLM 与 VLA 的区别**：

| 对比项 | VLM（第 13 章） | VLA（第 14 章） |
| --- | --- | --- |
| 输入 | 图像 + 语言 | 多路图像 + 语言 + 机器人本体状态 |
| 输出 | 文本 / JSON（如选择哪个目标） | 连续动作（关节目标/动作块） |
| 训练数据 | 大规模图文数据 + 视觉指令数据 | 机器人示教数据（观察—动作对），常用行为克隆、flow matching 等 |
| 执行方式 | 给出高层语义决策，交给 Nav2/控制器执行 | 输出动作块，执行若干步后再观察、再预测（滚动时域闭环） |
| 主要难点 | 语义理解、事实性、 Prompt 约束 | 连续精确控制、动作时序、误差会改变后续输入、数据依赖具体机器人实体 |

**VLA 的基本结构**（以 π0.5 为例）：视觉编码器 + 预训练视觉语言模型（VLM）主干 + 机器人状态 token + 动作专家（action expert）；动作专家通过 flow matching 生成连续动作块。在 G2 本章案例中：

- 3 路相机：头部 `top_head`、左腕 `hand_left`、右腕 `hand_right`；
- 16 维状态 = 左臂 7 + 右臂 7 + 左夹爪 1 + 右夹爪 1（或加腰部 5 关节的 21 维）；
- 动作类型 `JOINT_ABS`，绝对关节目标，动作块长度 `action_horizon=50`，每个动作在 Isaac Sim 中保持 4 个物理步；
- 控制端执行其中若干步后重新观察（`--execute-chunk`，即 receding horizon / 滚动时域闭环）。

**本次 π0.5 运行结果**：模型服务加载了 6.3 GiB 的 `9999` LoRA 微调 checkpoint（耗时 66.02 秒），服务信息为 `state_dim=16, action_dim=16, action_horizon=50, action_type=JOINT_ABS`。Prompt 为：

```text
Pick up the red block and place it into the empty box.
```

运行日志：

```text
[Task] red block 已通过物理抓取放入盒子（1/3）
[完成] 第56次重规划后完成red单物块入盒
```

调试记录：第一次使用默认 `--execute-chunk 0`（执行完整 50 步动作块）运行 180 次重规划仍未完成；第二次改为 `--execute-chunk 10`（每执行 10 步就重新观察、重新预测），在第 56 次重规划后成功。任务成功判定来自**物块真实进入盒子**，不是模型自报成功。

**机械臂数据采集与微调流程（学习笔记）**：

- 采集：`collect_data.py` 用脚本专家在 Isaac Sim 中执行固定位置的三色物块入盒示教，记录 3 路 RGB 图像、16 维状态、16 维绝对动作、Prompt、目标颜色和 `success`；原始数据按回合保存为 `episode_XXXX.npz`，采样率 10 Hz，默认先采固定位置、再加入轻微水平随机化。
- 格式交换：`convert_dataset.py` 把 NPZ 转换为 LeRobot 数据集，键名包括 `observation.images.top_head`、`hand_left`、`hand_right`、`observation.state`、`action`、`task`；所有相机名、状态名和关节顺序必须与运行时一致。
- 归一化与训练：`compute_norm_stats.py` 计算分位数归一化统计；`train.py` 可从已做 G2 对齐的 `instruction` checkpoint 初始化，使用 LoRA（`W' = W + BA`）进行单卡微调，推荐命令为 `--init instruction --exp-name color_blocks_lora_v1 --steps 10000 --batch-size 2 --fsdp-devices 1 --lora`；之后用 `serve_model.py --model finetuned` 加载对应 step 目录。
- 本次通过 `serve_model.py` 加载镜像中已提供的 `9999` 微调 checkpoint 完成推理；数据采集、LeRobot 转换、归一化与 LoRA 微调按课程内容学习并记录。

### 二、打卡结果截图

#### 图 12：第 13 章 Qwen3-VL 的目标观察板

![Qwen3-VL 候选目标观察板](images/12-chapter13-qwen-observation-board.jpg)

三色候选目标观察板（red / blue / yellow）作为图像输入；检测摘要中还有各颜色置信度与世界坐标。Qwen3-VL 选择了蓝色目标，并由 Nav2 导航成功。

#### 图 13：π0.5 运行成功 GIF（打卡要求）

![π0.5 红色物块入盒成功 GIF](images/13-pi05-red-success.gif)

GIF 展示 G2 双臂策略将红色物块抓起并放入盒子的过程（节选自动画，2 倍速播放；最终物块进入盒子的画面截取在模型完成动作、任务成功判定之后）。完整运行记录见 `artifacts/chapter14/run_record.txt`。

#### 图 14：π0.5 成功画面定格

![π0.5 红色物块入盒成功画面](images/14-pi05-red-success-poster.png)

任务判定成功时红色物块位于盒子内。

### 三、复现命令

**第 13 章（两个终端）**：

```bash
# 终端 1：Isaac Sim + 感知 + Qwen3-VL
cd /root/hello-robot
source env.sh
/root/isaacsim/python.sh code/code_chapter13/demo_vlm_navigation.py \
  --instruction "请导航到蓝色物体" \
  --vlm-model /root/gpufree-data/hello-robot/chapter13/Qwen3-VL-4B-Instruct \
  --yolo-model /root/gpufree-data/hello-robot/chapter13/yolov8l-world.pt \
  --vlm-python /root/hello-robot/.runtime/qwen3-vl/bin/python

# 终端 2：Nav2 与 RViz
cd /root/hello-robot
bash code/code_chapter13/run_nav2.sh
```

**第 14 章（两个终端）**：

```bash
# 终端 1：π0.5 模型服务
cd /root/hello-robot/code/code_chapter14
source ../../deployment/openpi_env.sh
export OPENPI_DATA_HOME=/root/gpufree-data/hello-robot/shared/openpi
openpi/.venv/bin/python serve_model.py --model finetuned \
  --checkpoint /root/gpufree-data/hello-robot/chapter14/checkpoints/pi05_g2_color_blocks/color_blocks_lora_v1/9999 \
  --port 8000

# 终端 2：Isaac Sim 闭环推理（本次成功参数）
cd /root/hello-robot
source env.sh
/root/isaacsim/python.sh code/code_chapter14/run_inference.py \
  --host 127.0.0.1 --port 8000 --target-color red \
  --execute-chunk 10 --max-replans 120
```

证据文件：`artifacts/chapter13/vlm_decision.json`、`artifacts/chapter13/detections.json`、`artifacts/chapter13/run_record.txt`、`artifacts/chapter14/run_record.txt`。
