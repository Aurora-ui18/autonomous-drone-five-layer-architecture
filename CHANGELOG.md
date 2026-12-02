# 更新日志（CHANGELOG）

本项目遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 格式。

---

## [1.0.3] - 2026-12-02 · 补记"不接入 move_base / Nav2"的设计决策

### 新增
- `docs/框架设计文档.md` §5.7：为什么规划层不接 `move_base` / Nav2 —— 静态已知场地（costmap 信息增益为零）、命令一次性幂等（流式速度会让安全证明失效）、控制权本在下层（位置环在飞控内闭环）、可审计性（可逐点检查并能单测的航点优于在线规划输出）四条理由；并写明"取形态不取运行时"的落法与决策翻转边界（动态障碍 / 车-like 底盘）
- `README.md` 核心设计决策补第 6 条（同一结论的压缩版）

---

## [1.0.2] - 2026-11-30 · 通用层自测与口径修正

### 新增
- `tests/`：28 项 pytest 单测，零 ROS 依赖，Windows / 无 ROS 环境可直接运行（`python -m pytest tests -q`）
  - 场地与宏格口径跨模块一致性（`uav_interfaces` 为唯一真相源）
  - G 题 30 格全覆盖、D 题 80 格蛇形遍历、航点场地内合法性
  - A\* 合法性 / 最短性 / 禁飞区避开 / 退化输入
  - 离线兜底禁飞区字面量与真相源逐格比对（从源码 AST 提取）

### 修复
- `common/path_planner.py`：模块 docstring 的 G 题场地描述与代码相反（写成 40dm×48dm、5 列×6 行、宏格中心坐标），实际为 X 48dm × Y 40dm、6 列 × 5 行、航点取宏格左下角
- `common/path_planner.py`：`select_farthest_target` 会把不可达目标（A\* 返回空路径）当成最佳目标返回，与自身 docstring 矛盾；改为跳过空路径
- `common/uav_interfaces.py`：`macro_cell_to_xy_dm` 注释误称返回宏格中心，实际返回左下角

---

## [1.0.1] - 2026-11-29 · 文档口径修正

### 修复
- `README.md` / `CHANGELOG.md`：2024D 接口数补「4 action」、2023G 补「1 action」，此前只统计 msg / srv
- `docs/框架设计文档.md` §10.2：明确 `uav_interfaces.py` 的**字段定义**是框架契约，Topic 名需按赛题语义命名，消除与 §10.1 的自相矛盾
- `docs/architecture.md`：记录层连边改为指向全链路话题节点，避免 mermaid 自包含子图渲染异常
- `README.md`：五层目录树标注为「历届完整仓库的目录约定」，避免被误读为本仓库结构

---

## [1.0.0] - 2026-08-30 · 首次开源发布

本仓库以独立开源项目形式发布「自主系统五层解耦架构」的**通用骨架**：

### 新增
- 五层解耦框架通用代码：公共层（`common`）、执行层（`execution`）、定位层（`localization`）、安全旁路（`safety`）、记录层（`logging`），共 12 个 Python 模块约 2900 行
- 全部自定义 ROS 接口：12 个消息（msg）、5 个服务（srv）、1 个动作（`Takeoff.action`）
- 最小骨架启动文件 `launch/skeleton_minimal.launch`（执行 + 定位 + 安全旁路 + 记录 5 节点）与通用参数示例 `config/skeleton_params.yaml`
- `CMakeLists.txt` / `package.xml` 面向开源仓库重整（安装清单与骨架节点对齐）
- 文档三件套：`README.md`（架构总览 / 快速开始 / 演进史）、`docs/architecture.md`（mermaid 图集）、`docs/框架设计文档.md` v2.1 与 `docs/使用说明.md` v2.2

---

## 框架演进史（跨五届赛事实飞迭代）

框架并非一次性设计，以下为历次实战迭代记录。每届任务均完成全流程实飞验证；各届代码规模与接口演进均为对仓库实际代码的统计。

### 2026 · 搜救飞行器（本科）—— 五层框架完善版（本仓库参考实现）
- 规模：29 个 .py / 约 6800 行 / 12 msg + 5 srv + 1 action
- 10Hz Timer 状态机 + 10Hz 流式 MAVLink 位姿命令，根治历史断连问题
- 新增 QR 出口解码、HSV + 白平衡三色目标检测（业务层）、A* 引导路径、三色投放、黑圆停机坪视觉伺服降落
- 双层安全监控成型：独立旁路 `safety_supervisor` 发布 CRITICAL 事件，状态机响应紧急降落

### 2023 · 空地协同智能消防系统 —— 五层框架演进
- 规模：26 个 .py / 约 4900 行 / 9 msg + 5 srv + 1 action
- 新增车机协同通信节点、火源检测（业务层）、6×5 全覆盖巡逻
- 五层结构在空地协同场景下进一步验证与扩展

### 2024 · 立体货架盘点无人机系统 —— ⭐ 五层解耦成型
- 规模：23 个 .py / 约 5450 行 / 11 msg + 8 srv + 4 action（首次出现自定义接口契约）
- **第一次整体重构**：平铺脚本（`demo.py` + 功能库 + 模型文件混放）拆分为 common / decision / execution / localization / perception / planning / safety / logging 分层结构
- 公共层接口集中管理（`uav_interfaces.py`）、安全旁路与记录层建立
- 27 届"全能库"的六种职责自此归位到各层专职节点（详见 README「一堂重构课」）

### 2025 · 野生动物巡查系统 —— 脚本式框架延续
- 规模：15 个 .py / 约 3300 行 / 无自定义接口
- 首次拆出地面站通信（`gs_comm`）与网格全覆盖路径规划（`path_planner`）独立模块，为五层化打下基础
- 仓库 `legacy/` 目录完整保留 27 届代码备份，见证逐届继承而非推倒重写

### 第 27 届 CRAIC 国赛 —— 框架雏形
- 规模：10 个 .py / 约 3800 行 / 无自定义接口
- 脚本式实现：主流程全部集中在 `demo.py`，864 行巨石库 `uav_library.py` 同时承担飞控控制、PWM 舵机、蜂鸣器、图像获取、定位等待、遥控数据、日志六种职责
- 首次完成完整实飞，暴露脚本堆叠在维护与复用上的问题，催生分层设计思想

---

[1.0.0]: https://github.com/Aurora-ui18/autonomous-drone-five-layer-architecture/releases/tag/v1.0.0
