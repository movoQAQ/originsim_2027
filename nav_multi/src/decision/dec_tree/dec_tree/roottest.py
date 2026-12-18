import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

import py_trees
import py_trees_ros

from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.qos import QoSProfile

from .topic_to_blackboard_node import TopicToBlackboardNode
from .tree.CheckNavState import CheckNavState
from .tree.GetDataFromYaml import GetDataFromYaml
from .tree.PubGoal import PubGoal
from .tree.BasicBehaviour import Condition, IfThenElse, Patrol, Switch
from .tree.ReachGoalDec import ReachGoalDec
from .tree.GimbalDec import GimbalDec
from .tree.Home import Home
from std_msgs.msg import Bool, Int32, Float32
from geometry_msgs.msg import Twist


"""

1. Sequence（且）
   顺序执行所有子节点；遇到 FAILURE 或 RUNNING 立即返回该状态，
   只有所有子节点都 SUCCESS 时才返回 SUCCESS。
   常用于“前置条件 + 执行动作”的流程链。

2. Selector（或）
   也可理解为 Fallback；顺序尝试子节点；
   遇到 SUCCESS 或 RUNNING 立即返回该状态，
   只有所有子节点都 FAILURE 时才返回 FAILURE。
   常用于“优先级选择”或“多个备选方案”。

3. Parallel
   同时 tick 所有子节点；返回状态由 policy 决定。
   SuccessOnAll 表示全部 SUCCESS 才 SUCCESS，
   SuccessOnOne 表示任一 SUCCESS 即 SUCCESS。
   常用于多个检测、监听、更新任务并行执行。

4. Switch
   自定义 Composite；根据 Blackboard 中指定变量的值选择并 tick
   对应子节点，最终返回被选中子节点的状态。
   若无匹配且无默认子节点，则返回 FAILURE。
   常用于根据 mode 或状态机变量选择不同子树。

5. IfThenElse
   自定义 Composite；先 tick condition 子节点。
   condition 返回 SUCCESS 时执行 then_child；
   返回 FAILURE 时执行 else_child；
   返回 RUNNING 时自身返回 RUNNING。
   最终返回被执行分支的状态。

"""


"""
几点修改说明：

1. Patrol 类中的 random 参数定义：
   0：内部点按照固定顺序，不巡逻
   1：内部点随机巡逻
   2：外部点随机巡逻

2. Patrol 类中 name 的声明：
   请和 YAML 文件中的点对应，记得在 YAML 中补充声明。
"""


# ---------------- START 数据预处理 Parallel ----------------
def create_get_data(node, qos_profile, nav):
    get_data = py_trees.composites.Parallel(
        name="get_data",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll()
    )

    get_data_from_yaml = GetDataFromYaml(
        name="get_data_from_yaml",
        yaml_name="rm_test",
        node=node
    )

    check_nav_state = CheckNavState(
        name="check_nav_state",
        nav=nav,
        node=node
    )

    get_data.add_children([
        get_data_from_yaml,
        check_nav_state
    ])

    return get_data
# ---------------- END 数据预处理 Parallel ----------------


# ------------ START SUBTREE 回家 ----------------
def condition_home(patrol):
    is_hp_full = (
        patrol.blackboard.Referee.remain_hp >= 399
    )

    is_hp_low = (
        patrol.blackboard.Referee.remain_hp
        < patrol.yaml.blood_limit
    )

    is_bullet_low = (
        patrol.blackboard.Referee.bullet_remaining_num_17mm
        < 75
    )

    is_bullet_empty = (
        patrol.blackboard.Referee.bullet_remaining_num_17mm
        <= 0
    )

    is_final_minute = (
        patrol.blackboard.Referee.stage_remain_time
        <= 62
    )

    patrol.got_bullet = False

    """
    需要回家需要满足的条件：

    case 1：
    比赛前六分钟没血或没弹就回家，
    直到血量满且子弹充足。

    case 2：
    进入最后一分钟，没有在最后一分钟拿到弹，
    且血量低或弹丸耗尽，
    直到血量回满并且拿到弹再离开。

    case 3：
    最后一分钟已经拿到过弹后，
    仅在血量不足时回家，
    血量回满后离开。
    """

    if is_final_minute:
        patrol.got_bullet = (
            patrol.blackboard.Referee.bullet_remaining_num_17mm
            - patrol.bullet_remain_last
            > 200
        )

    if patrol.got_bullet_in_final_minute:
        if is_hp_low:
            return True
        elif (
            not is_hp_full
            and patrol.blackboard.dec_now.rsplit("_", 1)[0]
            == "home"
        ):
            return True

    else:
        if is_hp_low or is_bullet_empty:
            return True

        if (
            (not is_hp_full or is_bullet_low)
            and patrol.blackboard.dec_now.rsplit("_", 1)[0]
            == "home"
        ):
            return True

    return False
# ---------------- END SUBTREE 回家 ----------------


# ------------ START SUBTREE 打符 ----------------
def create_buff_tree(node, qos_profile, nav):
    """
    打符决策子树。

    比赛总时长按照 420 秒计算：
        420～240 秒：比赛开始后的前三分钟；
        小于 240 秒：不再进入打符子树。

    不在行为树中维护打符次数。
    是否可以再次打符，完全由裁判系统中的 buff_status 决定。
    """

    buff_tree = py_trees.composites.Sequence(
        name="buff_sequence",
        memory=False
    )

    # 大时间判断：
    # 比赛开始后的前三分钟允许进入打符子树。
    buff_time_condition = Condition(
        name="buff_time_condition",
        node=node,
        keys=["Referee"],
        condition_func=lambda value: (
            240
            <= value["Referee"].stage_remain_time
            <= 420
        )
    )

    # 判断 buff 当前是否处于可激活状态。
    #
    # 这里暂时假设：
    # buff_status == 1 表示可以激活。
    #
    # 必须根据 referee.msg 中 buff_status 的实际定义修改状态码。
    buff_can_activate_condition = Condition(
        name="buff_can_activate_condition",
        node=node,
        keys=["Referee"],
        condition_func=lambda value: (
            value["Referee"].buff_status == 1
        )
    )

    # 前往 YAML 中配置的 buff 点。
    goto_buff = Patrol(
        name="buff",
        node=node,
        nav=nav,
        random=0,
        points_key="buff"
    )

    buff_tree.add_children([
        buff_time_condition,
        buff_can_activate_condition,
        goto_buff
    ])

    return buff_tree
# ------------ END SUBTREE 打符 ----------------


###################### MAIN TREE START ######################
def create_main_tree(node, qos_profile, nav):
    first_layer = py_trees.composites.Selector(
        name="first_layer_selector",
        memory=False
    )

    # 第一优先级：回家
    goto_home = Home(
        name="home",
        node=node,
        nav=nav,
        condition_func=condition_home,
        points_key="home"
    )

    # 第二优先级：打符
    buff_tree = create_buff_tree(
        node=node,
        qos_profile=qos_profile,
        nav=nav
    )

    # 第三优先级：前往 mid
    goto_mid = Patrol(
        name="mid",
        node=node,
        nav=nav,
        random=0,
        points_key="mid"
    )


    # 第四优先级：前往 start
    goto_start = Patrol(
        name="start",
        node=node,
        nav=nav,
        random=0,
        points_key="start"
    )

    first_layer.add_children([
        goto_home,
        buff_tree,
        goto_mid,
        goto_start
    ])

    return first_layer
###################### MAIN TREE END ######################


# ---------------- START 发布点以及对应的决策 ----------------
def create_pub_goal_and_behaviour(node, qos_profile, nav):
    pub_goal_and_behaviour = py_trees.composites.Sequence(
        name="pub_goal_and_behaviour_sequence",
        memory=False
    )

    # 发布当前决策点对应的导航目标
    pub_goal = PubGoal(
        name="pub_goal",
        nav=nav
    )

    # 到达 mid 点后发布 nav_pitch
    nav_pitch = ReachGoalDec(
        name="PitchDec",
        node=node,
        topic_name="/serial/nav_pitch",
        condition=lambda bb: (
            bb.dec_now.rsplit("_", 1)[0] == "mid"
        )
    )

    # 到达 buff 点后发布进入 buff 模式的请求
    buff_dec = ReachGoalDec(
        name="RequestBuffDec",
        node=node,
        topic_name="/request_buff",
        condition=lambda bb: (
            bb.dec_now.rsplit("_", 1)[0] == "buff"
        )
    )

    pub_goal_and_behaviour.add_children([
        pub_goal,
        nav_pitch,
        buff_dec
    ])

    return pub_goal_and_behaviour
# ---------------- END 发布点以及对应的决策 ----------------

def create_root_tree(node, qos_profile, nav):
    root = py_trees.composites.Sequence(
        name="root",
        memory=False
    )

    root.add_children([
        create_get_data(
            node=node,
            qos_profile=qos_profile,
            nav=nav
        ),
        create_main_tree(
            node=node,
            qos_profile=qos_profile,
            nav=nav
        ),
        create_pub_goal_and_behaviour(
            node=node,
            qos_profile=qos_profile,
            nav=nav
        )
    ])

    return root


def main(args=None):
    rclpy.init(args=args)

    qos_profile = QoSProfile(depth=10)

    receiver_node = TopicToBlackboardNode(
        qos_profile=qos_profile
    )

    node = Node("tree_node")
    nav = BasicNavigator()

    period_ms = 100

    root = create_root_tree(
        node=node,
        qos_profile=qos_profile,
        nav=nav
    )

    tree = py_trees_ros.trees.BehaviourTree(root)

    tree.setup(node=node)
    tree.tick_tock(period_ms=period_ms)

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(receiver_node)

    print(py_trees.display.ascii_tree(root))

    try:
        executor.spin()

    finally:
        executor.shutdown()

        node.destroy_node()
        receiver_node.destroy_node()

        rclpy.shutdown()