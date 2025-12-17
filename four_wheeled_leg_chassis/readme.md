第一个终端
source install/setup.bash
sleep 25 && /home/fudan/4wheel/install/four_wheeled_leg_chassis/lib/four_wheeled_leg_chassis/four_wheeled_leg_chassis_0509
电机使能

重新启动代码不成功
etc/init.d/ethercat restart  //重启ethercat


//启动ros手柄节点
ros2 run joy joy_node 

#ros2 topic echo /joy //查看手柄状态

//启动手柄控制脚本
python3 /home/fudan/4wheel/src/four_wheeled_leg_chassis/script/joy_to_twist_X.py //启动手柄控制脚本



python3  /home/fudan/4wheel/src/four_wheeled_leg_chassis/script/four_wheel_trajectory_node.py

//启动tcp接受代码
python3  /home/fudan/4wheel/src/four_wheeled_leg_chassis/script/tcp_leg_nine.py


修改前进后退距离

第一段前进  54行 self.move_forward_once(speed=150.0, duration=2)  速度、时间
第二段前进  59行 self.move_forward_once(speed=150.0, duration=0.3)

后退        76行 self.move_back_once(speed=150.0, duration=3.3)
