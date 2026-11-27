#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
import sys
import termios
import tty
import select

msg = """
Robot Car Klavye Kontrolü
---------------------------
w/W : İleri git
a/A : Sola dön
d/D : Sağa dön
s/S : Dur
q/Q : Çıkış

CTRL-C çıkış için
"""

def getKey():
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

if __name__ == "__main__":
    settings = termios.tcgetattr(sys.stdin)
    
    rospy.init_node('keyboard_control')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

    linear_speed = 0.5  # İleri hız
    angular_speed = 0.8  # Dönüş hızı
    
    try:
        print(msg)
        
        while not rospy.is_shutdown():
            key = getKey()
            twist = Twist()
            
            if key == 'w' or key == 'W':
                twist.linear.x = linear_speed
                twist.angular.z = 0.0
                print("İleri")
            elif key == 'a' or key == 'A':
                twist.linear.x = linear_speed
                twist.angular.z = angular_speed
                print("Sola")
            elif key == 'd' or key == 'D':
                twist.linear.x = linear_speed
                twist.angular.z = -angular_speed
                print("Sağa")
            elif key == 's' or key == 'S':
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                print("Dur")
            elif key == 'q' or key == 'Q' or key == '\x03':
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                pub.publish(twist)
                break
            
            pub.publish(twist)

    except Exception as e:
        print(e)

    finally:
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        pub.publish(twist)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
