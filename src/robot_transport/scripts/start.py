#!/usr/bin/env python3
import rospy
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
import actionlib
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Quaternion

class AutoPhotoNavigation:
    def __init__(self):
        rospy.init_node('auto_photo_navigation', anonymous=True)
        self.bridge = CvBridge()

        # 初始化类属性（确保回调函数使用的属性先定义）
        self.take_photo = False
        self.waypoints = []
        self.current_waypoint_index = 0
        self.photo_save_path = "/home/demo/yolov5-master/data/images"  # 根据实际修改

        # 创建图像订阅（确保属性已初始化后再订阅）
        self.image_sub = rospy.Subscriber('/cam', Image, self.image_callback)

        # 初始化导航客户端
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(5))
        rospy.loginfo("AutoPhotoNavigation initialized, take_photo ready.")

    def image_callback(self, msg):
        """处理图像消息，触发拍照时保存图片"""
        if self.take_photo:
            try:
                # 转换图像格式
                cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
                # 生成保存路径（确保路径格式正确）
                image_name = f"photo_{self.current_waypoint_index}.jpg"
                full_path = f"{self.photo_save_path}/{image_name}"  # 使用f-string自动处理路径分隔符
                # 保存图片
                cv2.imwrite(full_path, cv_image)
                rospy.loginfo(f"成功保存照片：{full_path}")
                self.take_photo = False  # 重置拍照标志
            except Exception as e:
                rospy.logerr(f"保存照片失败：{str(e)}")

    def add_waypoint(self, position, orientation):
        """将用户指定的导航点转换为MoveBaseGoal格式并添加到列表"""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        # 填充位置信息
        goal.target_pose.pose.position.x = position["x"]
        goal.target_pose.pose.position.y = position["y"]
        goal.target_pose.pose.position.z = position["z"]
        # 填充姿态信息（四元数）
        goal.target_pose.pose.orientation = Quaternion(
            x=orientation["x"],
            y=orientation["y"],
            z=orientation["z"],
            w=orientation["w"]
        )
        self.waypoints.append(goal)

    def navigate_to_waypoint(self, photo_points):
        """递归导航到指定的导航点列表，到达拍照点时触发拍照"""
        # 检查节点是否已关闭，避免无效调用
        if rospy.is_shutdown() or self.current_waypoint_index >= len(self.waypoints):
            return

        current_goal = self.waypoints[self.current_waypoint_index]
        self.move_base.send_goal(current_goal)
        rospy.loginfo(f"正在导航到第 {self.current_waypoint_index} 个目标点")

        # 等待导航结果（超时60秒）
        if self.move_base.wait_for_result(rospy.Duration(60)):
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("成功到达目标点")
                # 触发拍照（如果当前点是拍照点）
                if self.current_waypoint_index in photo_points:
                    self.take_photo = True
                # 移动到下一个目标点
                self.current_waypoint_index += 1
                self.navigate_to_waypoint(photo_points)  # 递归导航
            else:
                rospy.logerr(f"导航失败，状态码：{state}")
        else:
            self.move_base.cancel_goal()
            rospy.logerr("导航超时，已取消目标")

    def run(self):
        """主流程：获取用户输入、处理导航点、启动导航"""
        # 预设导航点（用户可自定义）
        predefined_waypoints = [
        {
            "position": {"x": 3.2480380535125732, "y": -0.018885135650634766, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7189128925798332, "w": 0.6951001747104494}
        },
        {
            "position": {"x": 3.2611098289489746, "y": 0.6809267997741699, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.9999981779099705, "w": 0.0019089726920353278}
        },
        {
            "position": {"x": 2.6811890602111816, "y": 0.7351350784301758, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7031206916470938, "w": 0.7110705260223577}
        },
        {
            "position": {"x": 2.278829574584961, "y": 0.7441525459289551, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7028102107905597, "w": 0.7113774016712431}
        },
        {
            "position": {"x": 1.6052896976470947, "y": 0.7183921337127686, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7025432869457239, "w": 0.7116410120049984}
        },
        {
            "position": {"x": 1.2183520793914795, "y": 0.7120131254196167, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7024911120127548, "w": 0.7116925161494134}
        },
        {
            "position": {"x": 0.6420629024505615, "y": 0.704096794128418, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7026089456409802, "w": 0.7115761867188011}
        },
        {
            "position": {"x": 0.7038102149963379, "y": 1.5807292461395264, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.43163929759344016, "w": 0.9020462941407396}
        },
        {
            "position": {"x": 1.0675121545791626, "y": 1.9005951881408691, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.04846021207362573, "w": 0.9988251137440324}
        },
        {
            "position": {"x": 1.49245285987854, "y": 2.157886028289795, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.6601465019232154, "w": 0.7511368690182516}
        },
        {
            "position": {"x": 1.5385291576385498, "y": 2.717924118041992, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.6597445855490855, "w": 0.7514899080085276}
        },
        {
            "position": {"x": 1.9342098236083984, "y": 3.0994648933410645, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.006609808951464038, "w": 0.9999781549742099}
        },
        {
            "position": {"x": 2.3583853244781494, "y": 2.9856884479522705, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.40841582273849847, "w": 0.9127959880153043}
        },
        {
            "position": {"x": 2.558119297027588, "y": 2.283240795135498, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.006464311068990256, "w": 0.9999791061229246}
        },
        {
            "position": {"x": 3.3331570625305176, "y": 2.3621702194213867, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7100650146481949, "w": 0.7041361196335966}
        },
        {
            "position": {"x": 3.3940587043762207, "y": 4.352957248687744, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.999973492613726, "w": 0.007281076150300691}
        },
        {
            "position": {"x": 3.0527899265289307, "y": 4.303186416625977, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.7117708844398614, "w": 0.7024117083760048}
        },
        {
            "position": {"x": 2.669312000274658, "y": 4.2886505126953125, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.7111878089691819, "w": 0.7030020628516067}
        },
        {
            "position": {"x": 1.516380786895752, "y": 4.295287132263184, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.7114636800910995, "w": 0.7027228699218702}
        },
        {
            "position": {"x": 1.0635478496551514, "y": 4.266317844390869, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.7206826496211587, "w": 0.6932651141771279}
        },
        {
            "position": {"x": 0.44453442096710205, "y": 4.243098735809326, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.9803158718038398, "w": 0.19743553755460885}
        },
        {
            "position": {"x": 0.18168914318084717, "y": 3.3691325187683105, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.778485022037401, "w": 0.627663182338607}
        },
        {
            "position": {"x": -0.018909692764282227, "y": 1.6211035251617432, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.718701767473324, "w": 0.6953184661942469}
        },
        {
            "position": {"x": -0.0005364418029785156, "y": 0.0594935417175293, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": -0.6951123327406948, "w": 0.7189011370639147}
        },
            # {
            #     "position": {"x": -8.621363639831543, "y": 0.6484752893447876, "z": 0.0},
            #     "orientation": {"x": 0.0, "y": 0.0, "z": 0.7088540200570035, "w": 0.7053552142353704}
            # },
        ]
        # 预设拍照点
        predefined_photo_points = []

 

 
        #开启调试功能，手动输入调试点
        while True:
            mode = input("请选择模式（1: 手动输入; 2: 使用预设）：")
            if mode == '1':
                # 获取用户输入的导航点编号
                valid_waypoints = self._get_valid_indices(
                    predefined_waypoints,
                    "请输入要去的导航点编号（用逗号分隔，如 0,1,2）：",
                    "导航点"
                )

                # 获取用户输入的拍照点编号
                valid_photo_points = self._get_valid_indices(
                    predefined_waypoints,
                    "请输入要拍照的导航点编号（用逗号分隔，如 0,1,2）：",
                    "拍照点"
                )
                break
            elif mode == '2':
                valid_waypoints = list(range(len(predefined_waypoints)))
                valid_photo_points = predefined_photo_points
                break
            else:
                print("输入无效，请输入 1 或 2。")
        
        
        
        # 开启全自动模式，使用预设导航拍照点
        # valid_waypoints = list(range(len(predefined_waypoints)))  # 使用所有导航点
        # valid_photo_points = predefined_photo_points


        
        
        # 添加用户选择的导航点到任务列表
        for idx in valid_waypoints:
            self.add_waypoint(
                predefined_waypoints[idx]["position"],
                predefined_waypoints[idx]["orientation"]
            )

        # 启动导航流程
        self.navigate_to_waypoint(valid_photo_points)

        # 任务完成后自动退出
        if self.current_waypoint_index == len(self.waypoints):
            rospy.loginfo("所有任务已完成，程序自动退出。")
            rospy.signal_shutdown("任务完成")

    def _get_valid_indices(self, point_list, prompt, point_type):
        """辅助函数：获取用户输入的有效索引（处理输入验证）"""
        while True:
            try:
                user_input = input(prompt).strip()
                if not user_input:
                    print(f"错误：未输入{point_type}编号，请重新输入。")
                    continue
                indices = [int(i.strip()) for i in user_input.split(',')]
                valid_indices = [i for i in indices if 0 <= i < len(point_list)]
                if not valid_indices:
                    print(f"错误：{point_type}编号无效（范围0-{len(point_list)-1}），请重新输入。")
                    continue
                return valid_indices
            except ValueError:
                print(f"错误：输入无效，请输入有效的整数{point_type}编号（如0,1,2）。")

if __name__ == "__main__":
    try:
        # 初始化导航与拍照控制类
        navigator = AutoPhotoNavigation()
        # 运行主流程
        navigator.run()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        # 捕获Ctrl+C或ROS中断信号，优雅终止
        rospy.loginfo("\n接收到终止信号，正在取消未完成的导航任务...")
        if navigator.move_base.is_active():
            navigator.move_base.cancel_all_goals()  # 取消所有未完成的导航目标
        rospy.loginfo("程序已安全终止，再见！")
