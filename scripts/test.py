#!/usr/bin/python3
import rospy
import sys, select, tty, termios
import tf

from std_msgs.msg import Float64MultiArray

if __name__ == "__main__":
    rospy.init_node("test")
    rate = rospy.Rate(50)

    vel_pub = rospy.Publisher("/joint_group_vel_controller/command", Float64MultiArray, queue_size=10)

    msg = Float64MultiArray()
    msg.data = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    old_settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())


    while not rospy.is_shutdown():

        if select.select([sys.stdin], [], [], 0.0001)[0]:
                key = sys.stdin.read(1)
                if key is not None:
                    if key == 'd':
                        msg.data[5] = 1.5
                    elif key == 'a':
                        msg.data[5] = -1.5
                    elif key == 'q':
                        msg.data[5] = 0.0

        vel_pub.publish(msg)
        rate.sleep()
    
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)