#!/usr/bin/python3
import rospy
import sys, select, tty, termios
import numpy as np

from UR3E_IK import UR3E_IK
from UR3E_IK import offset_control_cmd

from numpy import pi
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Float64MultiArray

def rad_to_deg(rad):
    return rad * 180.0/np.pi 

def compute_joint_vels(IK           : UR3E_IK,
                       joint_angles : np.array, 
                       target_vels  : np.array):
    
    joint_vels = IK.compute_joint_velocities(
        target_vel  = target_vels,
        current_pos = joint_angles
    )

    return joint_vels[0], joint_vels[1], joint_vels[2], joint_vels[3], joint_vels[4], joint_vels[5]

def publish_joint_angles(publisher    : rospy.Publisher, 
                         joint_angels : np.array):
    

    msg = JointState()
    msg.header.stamp = rospy.Time.now()
    msg.name = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    msg.position = list(joint_angels)
    publisher.publish(msg)

def set_velocity_callback(cmd:Float32MultiArray):
    global vx, vy, vz
    
    vx = cmd.data[0]
    vy = -cmd.data[1]
    vz = cmd.data[2]

th1, th2, th3, th4, th5, th6 = np.pi/2, -np.pi/2, np.pi/2, -np.pi, -np.pi/2, 0.0
vx, vy, vz  = 0.0, 0.0, 0.0

if __name__ =="__main__":
    rospy.init_node("linear_control")
    rate = rospy.Rate(50)
    
    joint_angle_publisher = rospy.Publisher('/joint_states', JointState, queue_size=10)

    old_settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())

    th1, th2, th3, th4, th5, th6 = np.pi/2, -np.pi/2, np.pi/2, -np.pi, -np.pi/2, 0.0

    inverse_kin = UR3E_IK()

    current_time = rospy.Time.now().to_sec()
    prev_time  = current_time

    vel = 0.05
    w_thresh = 10.0

    rospy.Subscriber('/set_end_effector_velocity', Float32MultiArray, set_velocity_callback)

    while not rospy.is_shutdown():
        try:
            current_time = rospy.Time.now().to_sec()
            dt = current_time - prev_time

            if select.select([sys.stdin], [], [], 0.0001)[0]:
                key = sys.stdin.read(1)
                if key is not None:
                    if key == 'd':
                        vx, vy, vz = vel, 0.0, 0.0
                    elif key == 'a':
                        vx, vy, vz = -vel, 0.0, 0.0
                    elif key == 'w':
                        vx, vy, vz = 0.0, 0.0, vel
                    elif key == 's':
                        vx, vy, vz = 0.0, 0.0, -vel
                    elif key == 'z':
                        vx, vy, vz = 0.0, vel, 0.0
                    elif key == 'x':
                        vx, vy, vz = 0.0, -vel, 0.0
                    elif key == 'q':
                        vx, vy, vz = 0.0, 0.0, 0.0
            
            offset_cmd = offset_control_cmd(np.array([vx, vy, vz]))

            w1, w2, w3, w4, w5, w6 = compute_joint_vels(inverse_kin, np.array([th1, th2, th3, th4, th5, th6]), offset_cmd.reshape(3))

            if abs(w1) < w_thresh and \
                abs(w2) < w_thresh and \
                abs(w3) < w_thresh and \
                abs(w4) < w_thresh and \
                abs(w5) < w_thresh and \
                abs(w6) < w_thresh:

                th1 += w1 * dt
                th2 += w2 * dt
                th3 += w3 * dt
                th4 += w4 * dt
                th5 += w5 * dt
                th6 += w6 * dt

                publish_joint_angles(
                    publisher    = joint_angle_publisher, 
                    joint_angels = np.array([th1, th2, th3, th4, th5, th6])
                )
            
            prev_time = current_time
            rate.sleep()
        except KeyboardInterrupt as e:
            break
    
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
            
