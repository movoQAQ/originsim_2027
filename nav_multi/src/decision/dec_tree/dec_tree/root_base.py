import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
import py_trees_ros
import py_trees
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.qos import QoSProfile
from .topic_to_blackboard_node import TopicToBlackboardNode
from .tree.CheckNavState import CheckNavState
from .tree.GetDataFromYaml import GetDataFromYaml
from .tree.PubGoal import PubGoal
from .tree.BasicBehaviour import Condition, IfThenElse, Patrol, Switch
from .tree.ReachGoalDec import ReachGoalDec
from .tree.GimbalDec import GimbalDec
from .tree.PubDec import PubDec
from .tree.Home import Home
from std_msgs.msg import Bool, Int32, Float32
from geometry_msgs.msg import Twist



"""

1. Sequence (且)
   顺序执行所有子节点；遇到 FAILURE 或 RUNNING 立即返回该状态，只有所有子节点都 SUCCESS 时才返回 SUCCESS。
   常用于“前置条件 + 执行动作”的流程链。

2. Selector (或)
   也可理解为 Fallback；顺序尝试子节点；遇到 SUCCESS 或 RUNNING 立即返回该状态，只有所有子节点都 FAILURE 时才返回 FAILURE。
   常用于“优先级选择”或“多个备选方案”。

3. Parallel
   同时 tick 所有子节点；返回状态由 policy 决定，例如 SuccessOnAll 表示全部 SUCCESS 才 SUCCESS，SuccessOnOne 表示任一 SUCCESS 即 SUCCESS。
   常用于多个检测、监听、更新任务并行执行。

4. Switch
   自定义 Composite；根据 blackboard 中指定变量的值选择并 tick 对应子节点，最终返回被选中子节点的 status；若无匹配且无默认子节点，则返回 FAILURE。
   常用于根据 mode / 状态机变量选择 attack、defence、patrol 等不同子树。 default:所有子节点都失败执行default

5. IfThenElse
   自定义 Composite；先 tick condition 子节点，condition 返回 SUCCESS 时执行 then_child，返回 FAILURE 时执行 else_child，返回 RUNNING 时自身返回 RUNNING；最终返回被执行分支的 status。
   常用于“如果条件成立则执行 A，否则执行 B”的二分支逻辑。


"""

"""
几点修改说明：
1. patrol类中的random参数定义：
    0   内部点按照固定顺序不巡逻
    1   内部点随机巡逻
    2   外部点随机巡逻

2.patrol类中name的声明：
    请和yaml文件中的点对应，记得在yaml中补充声明
"""


# ---------------- START 数据预处理 Parallel ----------------
def create_get_data(node,qos_profile,nav):
    get_data = py_trees.composites.Parallel(
        name="get_data",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll()
    )

    get_data_from_yaml = GetDataFromYaml(
        name="get_data_from_yaml",
        yaml_name="rmuc",
        node=node
    )

    check_nav_state = CheckNavState(
        name="check_nav_state",
        nav=nav,
        node=node
    )

    
    get_data.add_children(
        [get_data_from_yaml,check_nav_state]
    )

    return get_data
# ---------------- END 数据预处理 Parallel ----------------

###################### MAIN TREE START ######################
# ---------------- START 主树第一层 判断颠簸路段 Selector ----------------
def create_main_tree(node,qos_profile,nav):
    first_layer = py_trees.composites.Selector(
        name="first_layer_selector",
        memory=False
    )

    # 判断自己是不是在颠簸路段上面
    condition_pass_bumpy_node = Condition(
        name="condition_pass_bumpy_node",
        node=node,
        keys=["region_int"],
        condition_func= lambda values: values["region_int"] == 1,
    )

    normal_tree = create_normal_tree(node, qos_profile, nav)

    first_layer.add_children([condition_pass_bumpy_node, 
                              normal_tree])
    return first_layer
# ---------------- END 主树第一层 判断颠簸路段 Selector ----------------

# ---------------- START 第二层  正常导航 Selector ----------------
def create_normal_tree(node, qos_profile, nav):
    normal_tree = py_trees.composites.Selector(
        name="second_layer_selector",
        memory=False
    )

    goto_home = Home(
        name="home",
        node=node,
        nav=nav,
        condition_func = condition_home,
        points_key="home"
    )

    goto_sw = Patrol(
        name= "somewhere_in_home",
        node=node,
        nav=nav,
        random=0,
        points_key="somewhere_in_home"
    )

    goto_sw_mid = Patrol(
        name= "somewhere_in_mid",
        node=node,
        nav=nav,
        random=0,
        points_key="mid"
    )

    goto_sw_time_condition = IfThenElse(
        name="check_sw_time",
        condition_child=Condition(
            name="sw_time",
            node=node,
            keys=["Referee"],
            condition_func= lambda values: values["Referee"].stage_remain_time >= 300,
        ),
        then_child=goto_sw,
        else_child=goto_sw_mid
    )
    #打前哨站
    attack_outpost = create_attack_outpost_tree_has_energy(node,qos_profile,nav)
    
    # 堡垒回防
    back_to_fortress = create_subtree_return_fortress_tree(node, qos_profile, nav)

    #基地回防
    back_to_base = create_subtree_return_base_tree(node,qos_profile,nav)

    #击打小能量机关
    buff_hit = create_buff_tree(node,qos_profile,nav)

    #巡航
    go_on_patrol = create_patrol_tree(node,qos_profile,nav)


    normal_tree.add_children([
        # 回家
        goto_home,

        # 堡垒回防
        back_to_fortress,

        # 基地回防
        back_to_base,

        #打符
        buff_hit,

        # 打前哨站
        attack_outpost,

        # 巡航
        go_on_patrol,

        goto_sw_time_condition
                              ])
    return normal_tree
# ---------------- END 第二层 正常导航 Selector ----------------


# ---------------- START 第三层 打前哨站决策 Switch ----------------
def create_attack_outpost_tree_has_energy(node, qos_profile, nav):

    if_enemy_outpost_alive = py_trees.composites.Sequence(
        name="if_outpost_alive",
        memory=False,
    )

    #前往前哨站的打击点位，在敌方前哨前的位置，
    goto_outpost = Patrol(
        name="attack_outpost",
        node=node,
        nav=nav,
        random=0,
        points_key="outpost",
    )

    goto_outpost_mid = Patrol(
        name="attack_outpost_mid",
        node=node,
        nav=nav,
        random=0,
        points_key="outpost_mid",
    )

    # 检测对面前哨站点是否存活，且比赛时间到达一定时间，说明无人机并没有能打掉对面前哨站，此时需要哨兵补刀
    enemy_outpost_alive_condition = Condition(
        name="enemy_outpost_alive_condition",
        node=node,
        keys=["Referee"],
        condition_func=lambda value: value["Referee"].enemy_outpost_hp > 0 and value["Referee"].stage_remain_time <= 399                 ##开局打前哨
    )
    
    goto_outpost_time_condition = IfThenElse(
        name="check_outpost_time",
        condition_child=Condition(
            name="outpost_time",
            node=node,
            keys=["Referee"],
            condition_func= lambda values: values["Referee"].stage_remain_time >= 300,
        ),
        then_child=goto_outpost,
        else_child=goto_outpost_mid
    )


    if_enemy_outpost_alive.add_children([enemy_outpost_alive_condition, 
                                         goto_outpost_time_condition])

    return if_enemy_outpost_alive
# ---------------- END 第三层 打前哨站决策 Switch ----------------


# ------------ START SUBTREE  回家 ----------------
def condition_home(patrol):
        # return False
        is_hp_full = (patrol.blackboard.Referee.remain_hp >= 399)
        is_hp_low = (patrol.blackboard.Referee.remain_hp < patrol.yaml.blood_limit)
        is_bullet_low = (patrol.blackboard.Referee.bullet_remaining_num_17mm < 75)
        is_bullet_empty = (patrol.blackboard.Referee.bullet_remaining_num_17mm <= 0)
        is_final_minute = (patrol.blackboard.Referee.stage_remain_time <=62)
        patrol.got_bullet = False #在家里这一刻拿到弹了
        # print(f"got_bullet_in_final_minute:{patrol.got_bullet_in_final_minute},{patrol.got_bullet}")
        '''
        #     需要回家需要满足的条件：
        #     case1： 比赛前六分钟没血或没弹就回家，直到血量满且子弹足

        #     case2： 进入最后一分钟，没有在最后一分钟拿到弹，且血低或弹尽，直到血回满并且拿到弹再走

        #     case3： 最后一分钟并且在最后一分钟拿到过弹后，仅血量不足回家,血回满再走人

        #     都需要进行的：判断当前在补给区，并且距离下一波发弹的时间小于10s,则等待12s


        '''
        #   2min-4min 不回家 骗弹丸
        # if patrol.blackboard.Referee.stage_remain_time >= 150 and patrol.blackboard.Referee.stage_remain_time <= 300 :
        #     return False

        if is_final_minute:
            patrol.got_bullet =(patrol.blackboard.Referee.bullet_remaining_num_17mm - patrol.bullet_remain_last > 50) 
            
        #  最后一分钟并且拿到过弹后，仅血量不足回家,血回满再走 
        if  patrol.got_bullet_in_final_minute :
            if is_hp_low:
                return True
            elif (not is_hp_full) and patrol.blackboard.dec_now.rsplit("_", 1)[0] == "home":
                return True
        else: #其他情况 没血或者没弹回家，补充满再走
            if is_hp_low or is_bullet_empty: 
                return True
            # elif patrol.waiting_for == "home_phase_12s":
            #     return True
            elif ((not is_hp_full) or is_bullet_low) and patrol.blackboard.dec_now.rsplit("_", 1)[0] == "home"  : #血量没回满或者子弹不足，继续在家呆着
                return True
        return False
# ---------------- END  回家 ----------------

# ------------ START SUBTREE 打符 sequence ----------------
def create_buff_tree(node, qos_profile, nav):
    """
    打符决策子树。

    比赛总时长按照 420 秒计算：
        420～240 秒：比赛开始后的前三分钟；
        小于 240 秒：不再进入打符子树。

    不在行为树中维护打符次数。
    是否可以再次打符，完全由裁判系统中的 buff_status 决定。
    """

    # return py_trees.behaviours.Failure(name=" no buff ")
    buff_tree = py_trees.composites.Sequence(
        name="buff_sequence",
        memory=False
    )


  
    # 判断 buff 当前是否处于可激活状态。
    #
    # 这里暂时假设：
    # whether_buff_activate == 1 表示可以激活。
    # buff_status == 1 激活成功。 buff_status == 2 激活中。 buff_status == 0 未激活。
    # 必须根据 referee.msg 中 buff_status 的实际定义修改状态码。
    buff_can_activate_condition = Condition(
        name="buff_can_activate_condition",
        node=node,
        keys=["Referee"],
        condition_func=lambda values: (
            240 <= values["Referee"].stage_remain_time<= 420 
            and (
                values["Referee"].whether_buff_activate == 1
                or values["Referee"].buff_status == 2   
            )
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
        buff_can_activate_condition,
        goto_buff
    ])

    return buff_tree
# ------------ END SUBTREE 打符 sequence ----------------

# ---------------- START 第三层  巡航决策-高地or家 Switch ----------------
def create_patrol_tree(node, qos_profile, nav):


    # 守家
    goto_ally_base = Patrol(
        name="ally_base",
        node=node,
        nav=nav,
        random= 0,
        points_key="ally_base"
    )

    goto_sw = Patrol(
        name= "somewhere_in_home",
        node=node,
        nav=nav,
        random=0,
        points_key="somewhere_in_home"
    )
    # 上高地

    goto_mid_layer = create_goto_mid_subtree(node,qos_profile,nav)


   # SWITCH 接受云台手cmd

    patrol_where = Switch(
        name="patrol_where",
        node=node,
        key="Referee.rush_home",                                                
        cases={
            "0": py_trees.behaviours.Failure(name="receive_no_cmd"),
            "2": goto_mid_layer,
            "1": goto_ally_base,
        },
        default_child= goto_sw
    )

    return patrol_where



# ---------------- END 第三层  巡航决策-高地or家  Switch ----------------

# ------------ START SUBTREE 云台手cmd 高地  IfThenElse----------------
def create_goto_mid_subtree(node,qos_profile,nav):


    # 颠簸路段后有人时停留在一级台阶前的等待点
    goto_wait_point = Patrol(
        name="bumpy_wait_attack",
        node=node,
        nav=nav,
        random=0,
        points_key="bumpy_wait",
    )

    # 当在自己半场，我方颠簸路段后是否有车阻拦
    goto_mid_layer = IfThenElse(
        name="check_bumpy_exist_enemy_blocked",
        condition_child=Condition(
            name="bumpy_exist_enemy_blocked",
            node=node,
            keys=["Referee","region_area"],
            condition_func= lambda values: values["Referee"].bumpy_exist_enemy == 1 and values["region_area"] == 0,
        ),
        then_child=goto_wait_point,

        
        else_child=create_catch_and_patrol_tree(node, qos_profile, nav)
    )


    return goto_mid_layer

# ------------ END SUBTREE 云台手cmd 高地 IfThenElse ----------------




# ---------------- START SUBTREE 堡垒回防 Sequence ----------------
def create_subtree_return_fortress_tree(node, qos_profile, nav):
    return_fortress_tree = py_trees.composites.Sequence(
        name="energy_return_fortress_sequence",
        memory=False
    )
    condition_energy_return_fortress = Condition(
        name="energy_should_back_to_fortress",
        node=node,
        keys=["Referee"],
        condition_func=lambda value: value["Referee"].fortress_status == 1
    )
    #串口还没写
    goto_fortress_home = Patrol(
        name="goto_fortress",
        node=node,
        nav=nav,
        random=0,
        points_key="fortress_when_at_home"
    )
    goto_fortress_mid = Patrol(
        name="goto_fortress",
        node=node,
        nav=nav,
        random=0,
        points_key="fortress_when_at_mid"
    )
    where_to_fortress = Switch(
        name="energy_where_to_fortress",
        node=node,
        key="region_area",
        cases={
            "0": goto_fortress_home,
            "1": goto_fortress_mid
        },
        default_child=goto_fortress_home
    )
    return_fortress_tree.add_children([condition_energy_return_fortress, where_to_fortress])
    return return_fortress_tree
# ---------------- END SUBTREE 堡垒回防 Sequence ----------------

# ---------------- START SUBTREE 基地回防 Sequence ----------------
def create_subtree_return_base_tree(node, qos_profile, nav):
    back_to_base_tree = py_trees.composites.Sequence(
        name="back_to_base_sequence",
        memory=False
    )

    # 判断我方基地中镖条件，dart_status变量名参考 referee.msg串口
    condition_back_to_base = Condition(
        name="should_back_to_base",
        node=node,
        keys=["Referee"],
        condition_func=lambda value: value["Referee"].dart_status == 4 or value["Referee"].dart_status == 5
    )
    #串口还没写

    # 前往我方基地的节点，专门用于基地回防（制导镖开花）
    goto_ally_base = Patrol(
        name="ally_base",
        node=node,
        nav=nav,
        random= 0,
        points_key="ally_base"
    )

    back_to_base_tree.add_children([condition_back_to_base, 
                                    goto_ally_base])
    return back_to_base_tree
# ---------------- END SUBTREE 基地回防 Selector ----------------


# ---------------- START SUBTREE 雷达抓人 + 高地巡逻 Selector ----------------
def create_catch_and_patrol_tree(node, qos_profile, nav):
    catch_and_patrol_tree = py_trees.composites.Selector(
        name="catch_and_patrol_selector",
        memory=False
    )

    # 抓英雄
    catch_hero = py_trees.composites.Sequence(
        name="catch_hero_selector",
        memory=False
    )

    #判断是否有英雄存在某个点位，处于可打击状态
    condition_catch_hero_node = Condition(
        name="catch_hero_condition",
        node=node,
        keys=["Referee"],
        condition_func= lambda values: values["Referee"].catch_hero != 0,
    )
    # 前往打击英雄的点位，打击英雄的点位由雷达发出，所以random等于2
    goto_enemy_hero = Patrol(
        name="hero",
        node=node,
        nav=nav,
        random=2,
        points_key="hero"
    )

    catch_hero.add_children([condition_catch_hero_node, 
                             goto_enemy_hero])

    # 抓工程
    catch_engineer = py_trees.composites.Sequence(
        name="catch_engineer_selector",
        memory=False
    )

    # 判断是否有工程存在某个点位，处于可打击状态
    condition_catch_engineer_node = Condition(
        name="catch_engineer_condition",
        node=node,
        keys=["Referee"],
        condition_func= lambda values: values["Referee"].catch_engineer == 2,
    )

    # 前往打击工程的点位，打击工程的点位由雷达发出，所以random等于2
    goto_enemy_engineer = Patrol(
        name="engineer",
        node=node,
        nav=nav,
        random=0,
        points_key="engineer"
    )

    catch_engineer.add_children([condition_catch_engineer_node, 
                                 goto_enemy_engineer])


    # 保底-高地巡逻
    goto_mid = Patrol(
        name= "mid",
        node=node,
        nav=nav,
        random=1,
        points_key="mid"
    )
    catch_and_patrol_tree.add_children([catch_hero,
                                        catch_engineer,
                                        goto_mid])

    return catch_and_patrol_tree
# ---------------- END SUBTREE 雷达抓人 + 高地巡逻 Selector ----------------


###################### MAIN TREE END ######################




# ---------------- START 发布点以及对应的决策 --------------------------------
def create_pub_goal_and_behaviour(node, qos_profile, nav):
    pub_goal_and_behaviour = py_trees.composites.Sequence(
        name="pub_goal_and_behaviour_sequence",
        memory=False
    )

    pub_goal = PubGoal(
        name="pub_goal",
        nav=nav
    )
    nav_pitch = ReachGoalDec(
        name="PitchDec",
        node=node,
        topic_name="/serial/nav_pitch",
        condition=lambda bb: bb.dec_now.rsplit("_", 1)[0] == "attack_outpost" or bb.dec_now.rsplit("_", 1)[0] == "attack_outpost_mid"# 不提取uuid！
    )


    buff_dec = ReachGoalDec(
        name="RequestBuffDec",
        node=node,
        topic_name="/request_buff",
        condition=lambda bb: bb.dec_now.rsplit("_", 1)[0] == "buff" # 不提取uuid！
    )
    #没有完全写完,这里的buff应该和开始buff的patrol的名字是完全一样的
    attack_posture = PubDec(
        name="AttackPostureDec",
        node=node,
        topic_name="/force_posture",
        value_func=lambda bb: (
            4 if  (cond := bb.Referee.rush_home == 2 and bb.region_area == 1 ) and  bb.reach_goal
            else 5 if cond and not bb.reach_goal 
            else 6 if  bb.Referee.rush_home == 1 and not bb.reach_goal
            else 0
        ),
        blackboard_keys=["dec_now", "Referee","region_area","reach_goal"]
    )

    # nav_gimbal = GimbalDec(
    #     name="gimbal_dec",
    #     node=node,
    # )


    pub_goal_and_behaviour.add_children([ nav_pitch, pub_goal,buff_dec,attack_posture])

    return pub_goal_and_behaviour



# ---------------- END 发布点以及对应的决策 --------------------------------
def create_root_tree(node, qos_profile, nav):
    root = py_trees.composites.Sequence(
        name="root",
        memory=False,
    )
    root.add_children([
        create_get_data(node, qos_profile, nav),
        create_main_tree(node, qos_profile, nav),
        create_pub_goal_and_behaviour(node,qos_profile,nav)
    ])
    return root



def main(args = None):
    rclpy.init(args=args)
    qos_profile = QoSProfile(depth=10)
    receiver_node = TopicToBlackboardNode(qos_profile=qos_profile)
    node = Node("tree_node")
    nav = BasicNavigator()
    period_ms = 100
    root = create_root_tree(node, qos_profile, nav)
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