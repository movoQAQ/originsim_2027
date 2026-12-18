import rclpy
from rclpy.node import Node
import rclpy.qos
from referee_msg.msg import Referee
from rm_interfaces.msg import RequestAutoAimIgnore

class Invicible(Node):
    def __init__(self,name:str):
        super().__init__(node_name=name)
        self.sub_referee = self.create_subscription(Referee, '/Referee', self.referee_callback,rclpy.qos.qos_profile_system_default)
        self.pub_inv=self.create_publisher(RequestAutoAimIgnore,"/request_auto_aim_ignore",10)
        self.time_period= 0.05
        self.tiemr=self.create_timer(self.time_period,self.time_callback)
        self.Referee_data = Referee()
        self.invisible_list = {
            "1" : ["hero",0],                           #0是正常，1是无敌
            "2" : ["engineer",0],
            "3" : ["infantry3",0],
            "4" : ["infantry4",0],
            "6" : ["sentry",0],
        }

    def time_callback(self):
        msg=RequestAutoAimIgnore()
        msg.data = []
        for key, value in self.invisible_list.items():
            if value[1] == 1 :
                msg.data.append(int(key))                # 无敌时，发送给决策
            # self.get_logger().info(f"Check_invincible")
            
        
        self.pub_inv.publish(msg)
    def update_enemy_hp_status(self,enemy_name):
        enemy_invisible = getattr(self.Referee_data, "enemy_" + enemy_name + "_invincible") 
        return [enemy_name,enemy_invisible]
        
    def referee_callback(self,msg:Referee):
        try:
            self.Referee_data = msg
            if self.Referee_data.game_progress != 4 or self.Referee_data.stage_remain_time >415 or self.Referee_data.stage_remain_time  == 0: # 比赛并未开始
                return
            for key, value in self.invisible_list.items():
                self.invisible_list[key] = self.update_enemy_hp_status(value[0])
        except Exception as e:
            self.get_logger().error(f"Error occurred while updating Referee msg: {e}")
        return

def main(args=None):
    rclpy.init(args=args)
    node=Invicible("check_invicible")
    rclpy.spin(node)
    rclpy.shutdown()