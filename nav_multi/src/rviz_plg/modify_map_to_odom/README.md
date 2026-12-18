# modify_map_to_odom —— `map→odom` 手动对齐

持续广播一条静态关系的 `map → odom` 变换，平移与朝向由 config 的初值给出，
运行中可通过 RViz 的 `rviz_tf_shift` 面板实时修改。

包内没有独立的 `main()`，节点由 `rclcpp_components` 注册为组件 `modify_map_to_odom::ModifyMapToOdom`，
因此**推荐用 `ros2 launch`**：`rclcpp_components_register_node` 会额外生成
`install/modify_map_to_odom/lib/modify_map_to_odom/modify_map_to_odom_node`，
它只是把插件单独包一层的容器入口，**绕过 config 和组件容器**，实际不推荐使用。

---

## 1. 启动

```bash
cd ~/nav2027_origin
source install/setup.sh
ros2 launch modify_map_to_odom modify.launch.py
```

`modify.launch.py` 会建一个 `component_container_mt`（多线程组件容器，节点名 `multi_threaded_container`），
并把 `ModifyMapToOdom` 以名字 `modify_map_to_odom_node` 装进去，参数取自本包 `config/config.yaml`。

整车场景不需要单独启动：`bringup/startup.launch.py` 第 262–264 行已 include 本 launch，且已进 return 列表。

---

## 2. 参数

`config/config.yaml`：

```yaml
/**:
  ros__parameters:
    parent_frame : map
    target_frame : odom
    X: -1.9695935249328613
    Y: -1.7771155834197998
    Rotation : 0.0
    use_sim_time : False
```

| 参数 | 默认 / 当前值 | 说明 |
| --- | --- | --- |
| `parent_frame` | `map` | 父坐标系 |
| `target_frame` | `odom` | 子坐标系 |
| `X` / `Y` | `-1.96959` / `-1.77712` | 平移量（m） |
| `Rotation` | `0.0` | 绕 z 轴偏航（rad），源码里 z/pitch/roll 恒为 0 |
| `use_sim_time` | `False` | 构造函数里被 `set_parameter` **强制写死为 false**，配置成 true 也无效 |

节点声明 `X` / `Y` / `Rotation` 的代码默认值都是 `0.0`，上表的数值来自 config 文件，不是代码默认。

---

## 3. 运行机制

```
config.yaml 的 X/Y/Rotation
        │  启动时写入
        ▼
   共享内存 "direction" (3 × double)
        ├── rviz_tf_shift 面板：拖动方向盘 → 写入
        └── 本节点：每 10 ms 读一次 → 广播 map→odom
```

两条定时器：

| 定时器 | 周期 | 作用 |
| --- | --- | --- |
| `map_to_odom_publish_timer` | 10 ms（100 Hz） | 把共享内存的 `[X, Y, Rotation]` 组成本征变换并 `sendTransform` |
| `listen_keyboard_timer` | 100 ms | 重新 attach 共享内存，刷新 `directionArray` 指针 |

共享内存的 key 是字符串 `direction`，长度 3 个 `double`。本节点与 `rviz_plg/rviz_tf_shift` 用同一个 key，
所以 RViz 面板上的方向盘改了数值，这边下一个 10 ms 周期就跟着变 —— **不用重启、不用改 yaml**。
如果共享内存已存在（面板先起），本节点会 attach 并**用自己的 config 值覆盖**里面内容。

检查当前值：

```bash
ros2 run tf2_ros tf2_echo map odom
```

---

## 4. 使用前提

1. **必须在工作空间根目录执行 `source install/setup.sh`**（colcon `isolated` 布局，merged 写法无效）。
   确认环境：`ros2 pkg prefix modify_map_to_odom` 输出 `/home/sb/nav2027_origin/install/modify_map_to_odom`。
2. **同一终端内不要反复 source**，`COLCON_CURRENT_PREFIX` 会累积污染；出异常直接开新终端。
3. **`not found: .../local_setup.sh` 是无害提示**，判据是 `ros2 pkg list` 能列出本工作空间的包。
4. **本节点与 `tf.launch.py` 的 `map→odom` 互斥**：`tf.launch.py` 里那条 `map→odom`（0.88, -0.816, 0）
   已注释，就是为了改用本节点。两条同时发，TF 树会出现多父问题。
5. **不能与 `sc_relocalization` 这类真实定位同时广播 `map→odom`**，两者会互相打架。

---

## 5. 已知问题

| 问题 | 影响 |
| --- | --- |
| `use_sim_time` 被构造函数 `set_parameter` 硬写为 `false` | config 里改成 `True` 不生效，仿真下 TF 时间戳与本节点时钟可能不同源 |
| 源码里 `x = 0.88; y = -0.816;` 是初值残留，随即被共享内存覆盖 | 读代码时容易误以为这两个数是生效值，实际以 config 为准 |
| 共享内存 key 是硬编码字符串 `direction` | 两个工作空间同时跑会抢同一块内存 |
| 启动时若共享内存已存在，本节点会用 config 值**覆盖**面板上的现有值 | 面板调好的偏移量会被重置回 config |
| 只支持 X / Y / yaw，z 与 pitch / roll 恒为 0 | 无法修正俯仰、横滚方向的偏差 |
| `package.xml` 的 `description` 与 `license` 仍是 `TODO`，另声明了 `termios`/`fcntl` 未用的头 | `rosdep` 信息不完整 |
