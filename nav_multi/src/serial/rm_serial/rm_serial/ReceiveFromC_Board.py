import struct
import time
from referee_msg.msg import Referee
from rm_interfaces.msg import Gimbal
from std_msgs.msg import Float64
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from math import pi
import threading
import glob
import rclpy
import serial
import socket
import os


ENERGY_THRESHOLDS = [
    (0, 125),  # bit0: 剩余能量 > 125%
    (1, 100),  # bit1: 剩余能量 > 100%
    (2, 50),   # bit2: 剩余能量 > 50%
    (3, 30),   # bit3: 剩余能量 > 30%
    (4, 15),   # bit4: 剩余能量 > 15%
    (5, 5),    # bit5: 剩余能量 > 5%
    (6, 1),    # bit6: 剩余能量 > 1%
]

# 串口只允许本节点独占。发送节点通过 /serial/tx_bytes 话题提交待发送字节。
ser = None
serial_state_lock = threading.Lock()
serial_opened_at = None
serial_normal_reported = False

SERIAL_TX_SOCKET_PATH = '/tmp/rm_serial_tx.sock'
MAX_TX_FRAME_SIZE = 256


def open_serial_port(logger=None):
    """打开第一个可用的 ttyACM 设备，不再依赖 in_waiting 判断设备。"""
    global ser, serial_opened_at, serial_normal_reported

    with serial_state_lock:
        if ser is not None and ser.is_open:
            return True

    usb_devices = sorted(glob.glob('/dev/ttyACM*'))
    if logger is not None:
        logger.info(f'发现串口设备: {usb_devices}')
    else:
        print(usb_devices)

    for device in usb_devices:
        try:
            candidate = serial.Serial(
                port=device,
                baudrate=921600,
                timeout=0.02,
                write_timeout=0.1,
                exclusive=True,
            )
            candidate.reset_input_buffer()
            with serial_state_lock:
                # 另一个重连回调可能已经抢先连接成功。
                if ser is not None and ser.is_open:
                    candidate.close()
                    return True
                ser = candidate
                serial_opened_at = time.monotonic()
                serial_normal_reported = False
            if logger is not None:
                logger.info(f'串口已连接: {device}')
            else:
                print(f'device found: {device}')
            return True
        except (serial.SerialException, OSError) as exc:
            if logger is not None:
                logger.warning(f'无法打开 {device}: {exc}')
            else:
                print(f'Cannot open {device}: {exc}')

    with serial_state_lock:
        if ser is None or not ser.is_open:
            ser = None
    if logger is not None:
        logger.warning('No device found')
    else:
        print('No device found')
    return False


def close_serial_port(expected_port=None):
    """仅关闭预期的串口对象，避免重连竞态误关新连接。"""
    global ser, serial_opened_at, serial_normal_reported
    with serial_state_lock:
        if expected_port is not None and ser is not expected_port:
            return
        port = ser
        ser = None
        serial_opened_at = None
        serial_normal_reported = False
    if port is not None:
        try:
            if port.is_open:
                port.close()
        except (serial.SerialException, OSError):
            pass


class RNode(Node):
    def __init__(self):
        super().__init__("receive_c_node")
        self.declare_parameter('offset',0.005)
        self.br = TransformBroadcaster(self)
        self.publish_gimbal = self.create_publisher(Gimbal,"/serial/gimbal_status",10)
        self.publish_referee = self.create_publisher(Referee,"Referee",10)
        self.publish_connection_time = self.create_publisher(
            Float64,
            "/serial/connection_time",
            rclpy.qos.QoSProfile(
                depth=1,
                reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.declare_parameter('use_fake_referee', False)
        self.declare_parameter('self_color', 'red')

        self.use_fake_referee = self.get_parameter('use_fake_referee').get_parameter_value().bool_value
        print(self.use_fake_referee)
        self.color = 1 if( self.get_parameter('self_color').get_parameter_value().string_value == 'red') else 0 #0 打红 1打蓝
        if self.use_fake_referee == True:
            self.get_logger().warning("Using fake referee, no referee data will be published")

        # 发送节点通过 Unix Domain Datagram Socket 提交完整串口帧，
        # 不再使用 ROS 2 Topic 进行进程间 TX 传输。
        self._stop_event = threading.Event()
        self._tx_socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            os.unlink(SERIAL_TX_SOCKET_PATH)
        except FileNotFoundError:
            pass
        self._tx_socket.bind(SERIAL_TX_SOCKET_PATH)
        self._tx_socket.settimeout(0.1)
        self.get_logger().info(
            f'串口 TX Unix Socket 已监听: {SERIAL_TX_SOCKET_PATH}'
        )

        self.reconnect_timer = self.create_timer(1.0, self.ensure_serial_connected)


    def ensure_serial_connected(self):
        if ser is None or not ser.is_open:
            open_serial_port(self.get_logger())

    def serial_tx_loop(self):
        """Unix Domain Datagram Socket -> 串口。

        每次收到一帧后会清空当前已积压的数据报，只发送最新一帧，
        防止控制指令因进程短暂调度延迟而形成旧数据队列。
        """
        while rclpy.ok() and not self._stop_event.is_set():
            try:
                latest = self._tx_socket.recv(MAX_TX_FRAME_SIZE)
            except socket.timeout:
                continue
            except OSError as exc:
                if not self._stop_event.is_set():
                    self.get_logger().error(f'TX Unix Socket 接收失败: {exc}')
                break

            # 仅保留内核接收队列中的最新完整帧。
            self._tx_socket.setblocking(False)
            try:
                while True:
                    try:
                        pending = self._tx_socket.recv(MAX_TX_FRAME_SIZE)
                        if pending:
                            latest = pending
                    except BlockingIOError:
                        break
                    except OSError:
                        break
            finally:
                self._tx_socket.settimeout(0.1)

            if not latest:
                continue

            port = ser
            if port is None or not port.is_open:
                self.get_logger().warning(
                    '串口未连接，丢弃本次发送数据',
                    throttle_duration_sec=2.0,
                )
                continue

            try:
                written = port.write(latest)
                if written != len(latest):
                    self.get_logger().warning(
                        f'串口发送不完整: {written}/{len(latest)} bytes'
                    )
            except (
                serial.SerialException,
                serial.SerialTimeoutException,
                OSError,
            ) as exc:
                self.get_logger().error(f'串口写入失败: {exc}')
                close_serial_port(port)

    def _read_exact(self, port, size):
        data = bytearray()
        while len(data) < size and rclpy.ok() and not self._stop_event.is_set():
            chunk = port.read(size - len(data))
            if chunk:
                data.extend(chunk)
        return bytes(data)

    def receive_from_c(self):
        while rclpy.ok() and not self._stop_event.is_set():
            port = ser
            if port is None or not port.is_open:
                time.sleep(0.05)
                continue

            try:
                head = port.read(1)
                if not head:
                    continue
                if head[0] != 0xAA:
                    continue

                length_raw = self._read_exact(port, 1)
                if len(length_raw) != 1:
                    continue

                frame_length = length_raw[0]
                if frame_length < 4 or frame_length > 255:
                    self.get_logger().warning(f'收到非法帧长度: {frame_length}')
                    continue

                remaining = self._read_exact(port, frame_length - 2)
                if len(remaining) != frame_length - 2:
                    continue

                frame = bytes((0xAA, frame_length)) + remaining
                rx_buffer = [f'{byte:02x}' for byte in frame]

                try:
                    self.parse_message(rx_buffer)
                except Exception as exc:
                    self.get_logger().error(f'解析串口帧失败: {exc}')

            except (serial.SerialException, OSError) as exc:
                self.get_logger().error(f'串口读取失败: {exc}')
                close_serial_port(port)
                time.sleep(0.1)

    def destroy_node(self):
        self._stop_event.set()
        try:
            self._tx_socket.close()
        except OSError:
            pass
        try:
            os.unlink(SERIAL_TX_SOCKET_PATH)
        except FileNotFoundError:
            pass
        close_serial_port()
        super().destroy_node()

    def pack_ros_message(self, fields, message, ros2_msg):
        """
        通用解析函数，将 message 按 fields 解析并赋值到 ros2_msg 对象。
        fields 支持两种格式：
        普通字段：
            (start, end, fmt, attr, comment)
        需要二次解包的字段：
            (start, end, fmt, attr, comment, decoder)
        decoder:
            一个函数，输入 struct.unpack 后得到的原始值，输出最终写入 ROS2 msg 的值。
        """
        for field in fields:
            start, end, fmt, attr, comment = field[:5]
            decoder = None
            if len(field) >= 6:
                decoder = field[5]
            hex_str = ''.join(message[start:end])
            raw_value = struct.unpack(fmt, bytes.fromhex(hex_str))[0]
            if decoder is not None:
                value = decoder(raw_value)
            else:
                value = raw_value
            setattr(ros2_msg, attr, value)
        return ros2_msg
    def parse_message(self,message):
        # 检查帧头4
        if message[0] != 'aa':
            raise ValueError("Invalid header")
        # 解析帧长度
        length = message[1]
        if len(message) != int(length,16):
            raise ValueError("Invalid message length")
        # 检查CRC校验位
        # crc = crc8(message[3:-1])
        # if crc != message[-1]:
        #     raise ValueError("CRC check failed")
        # 解析命令字
        cmd_id = message[2]
        if cmd_id == '18':
            # (起始位，终止位的后一位,ROS2_MSG中名称，中文名称)    
            fields = [
                (3, 5, '<H', 'remain_hp', '剩余血量'),
                (5, 7, '<H', 'max_hp', '总血量'),
                (7, 9, '<H', 'bullet_remaining_num_17mm', '剩余子弹'),
                (9, 11, '<H', 'bullet_cooling_speed', '热量冷却速率'),
                (11, 13, '<H', 'shooter_heat_limit', '枪口热量上限'),
                (13, 15, '<H', 'shooter_heat_now', '当前枪口热量'),
                (15, 16, '<B', 'remain_energy', '剩余底盘能量百分比', self.decode_energy_percent),
                (16, 17, '<B', 'health_state', '健康状态'),
                (17, 18, '<B', 'state_now', '当前姿态'),
                (18, 20, '<H', 'stage_remain_time', '比赛阶段剩余时间'),
                (20, 21, '<B', 'game_progress', '比赛阶段'),
                (21, 23, '<H', 'ally_outpost_hp', '我方前哨站血量'),
                (23, 25, '<H', 'ally_base_hp', '我方基地血量'),
                (25, 27, '<H', 'enemy_outpost_hp', '敌方前哨站血量'),
                (27, 29, '<H', 'enemy_base_hp', '敌方基地血量'),
                (29, 33, '<I', 'rfid_status', 'rifd'),
                (33, 34, '<B', 'fortress_status', '守堡垒'),
                (34, 35, '<B', 'enemy_outpost_alive', '前哨活'),
                (35, 36, '<B', 'catch_hero', '抓英雄'),
                (36, 37, '<B', 'catch_engineer', '抓工程'),
                (37, 38, '<B', 'rush_home', '冲家'),
                (38, 39, '<B', 'bumpy_exist_enemy', '路段有人'),
                (39, 40, '<B', 'enemy_base_flower', '对方基地开花'),
                (40, 41, '<B', 'could_fire', '发射机构'),                         
                (41, 42, '<B', 'whether_buff_activate', 'buff是否可以被激活 uint8'),
                (42, 43, '<B', 'buff_status', 'buff状态 uint8'),
                (43, 44, '<B', 'dart_status', '飞镖命中状态 uint8'),
                (44, 45, '<B', 'enemy_hero_invincible', '敌方英雄无敌 bool'),
                (45, 46, '<B', 'enemy_engineer_invincible', '敌方工程无敌 bool'),
                (46, 47, '<B', 'enemy_infantry3_invincible', '敌方3号步兵无敌 bool'),
                (47, 48, '<B', 'enemy_infantry4_invincible', '敌方4号步兵无敌 bool'),
                (48, 49, '<B', 'enemy_sentry_invincible', '敌方哨兵无敌 bool'),
                ]    
            referee_data = Referee()
            referee_data = self.pack_ros_message(fields, message, referee_data)
            if referee_data != None and self.use_fake_referee == False:
                self.publish_referee.publish(referee_data)
                self.report_serial_normal()
                    


        if cmd_id == '14':
            fields = [
                (3, 7, '<f', 'pitch', '俯仰角 float32'),
                (7, 11, '<f', 'roll', '横滚角 float32'),
                (11, 15, '<f', 'yaw', '偏航角 float32'),
                (15, 19, '<f', 'big_yaw', '大偏航角 float32'),

                (19, 20, '<B', 'mode', '模式 uint8'),

                # 四元数
                (20, 24, '<f', 'w', '四元数 w float32'),
                (24, 28, '<f', 'x', '四元数 x float32'),
                (28, 32, '<f', 'y', '四元数 y float32'),
                (32, 36, '<f', 'z', '四元数 z float32'),

                # 角速度
                (36, 40, '<f', 'small_yaw_speed', '小偏航角速度 float32'),
                (40, 44, '<f', 'pitch_speed', '俯仰角速度 float32'),

                # 子弹信息
                (44, 48, '<f', 'bullet_speed', '子弹速度 float32'),
                (48, 49, '<B', 'bullet_shoot_num', '子弹发射数量 uint8'),

                

            # print(message)

            ]  
            
            gimbal_msg = Gimbal()
            gimbal_msg = self.pack_ros_message(fields, message, gimbal_msg)
            # print(gimbal_msg)
            if gimbal_msg != None:
                self.publish_gimbal.publish(gimbal_msg)

    def report_serial_normal(self):
        """报告串口打开到首个有效裁判数据帧的耗时。"""
        global serial_normal_reported

        with serial_state_lock:
            if serial_opened_at is None or serial_normal_reported:
                return
            elapsed = time.monotonic() - serial_opened_at
            serial_normal_reported = True

        self.publish_connection_time.publish(Float64(data=elapsed))
        self.get_logger().info(
            f'串口正常连接，打开到首个有效 /Referee 用时: {elapsed:.3f} s'
        )
        
        
    def decode_energy_percent(self,raw_value: int) -> int:
        """
        将裁判系统反馈的底盘剩余能量 bit mask 解包为 int 百分比。
        """
        mask = int(raw_value) & 0x7F  # 只取 bit0 ~ bit6
        energy_percent = 0
        for bit, percent in ENERGY_THRESHOLDS:
            if mask & (1 << bit):
                energy_percent = max(energy_percent, percent)

        return int(energy_percent)

def main(args=None):
    rclpy.init(args=args)
    receive_c_node = RNode()
    open_serial_port(receive_c_node.get_logger())

    receive_thread = threading.Thread(
        target=receive_c_node.receive_from_c,
        name='serial_rx_thread',
        daemon=True,
    )
    tx_thread = threading.Thread(
        target=receive_c_node.serial_tx_loop,
        name='serial_tx_socket_thread',
        daemon=True,
    )
    receive_thread.start()
    tx_thread.start()

    try:
        rclpy.spin(receive_c_node)
    except KeyboardInterrupt:
        pass
    finally:
        receive_c_node.destroy_node()
        receive_thread.join(timeout=1.0)
        tx_thread.join(timeout=1.0)
        if rclpy.ok():
            rclpy.shutdown()
