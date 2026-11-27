#!/usr/bin/env python3
import rospy
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

class AutonomousControl:
    def __init__(self):
        rospy.init_node('autonomous_control', anonymous=True)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_callback)
        
        # Çarpışma engelleme parametreleri
        self.min_safe_distance = 0.5  # 50 cm
        self.turning_time = 0.5  # dönüş için bekleme süresi
        self.forward_speed = 0.5  # ileri hız
        self.turning_speed = 0.8  # dönüş hızı
        
        # Twist mesajı
        self.twist = Twist()
        self.obstacle_detected = False
        self.turn_direction = 1  # 1: sol, -1: sağ
        
        rospy.loginfo("Otonom kontrol başlatıldı")
        
    def scan_callback(self, scan_data):
        # Ön tarafa bak (±30 derece)
        front_distances = []
        
        # Açı aralığı hesaplama
        angle_min = scan_data.angle_min
        angle_increment = scan_data.angle_increment
        
        # Ön taraftaki mesafeleri topla
        front_angle = 30 * (math.pi / 180)  # 30 derece, radyan cinsinden
        
        for i, distance in enumerate(scan_data.ranges):
            angle = angle_min + (i * angle_increment)
            # -30 ile +30 derece arasındaki değerleri kontrol et
            if abs(angle) < front_angle and not math.isnan(distance) and not math.isinf(distance):
                front_distances.append(distance)
        
        # Engel tespiti
        self.obstacle_detected = False
        
        if front_distances:
            min_distance = min(front_distances)
            if min_distance < self.min_safe_distance:
                self.obstacle_detected = True
                # Dönüş yönünü değiştir (sol veya sağ)
                self.turn_direction = -self.turn_direction
        
        self.navigate()
        
    def navigate(self):
        if self.obstacle_detected:
            # Engel varsa dön
            self.twist.linear.x = 0.0
            self.twist.angular.z = self.turning_speed * self.turn_direction
            rospy.loginfo(f"Engel tespit edildi! {'Sola' if self.turn_direction > 0 else 'Sağa'} dönülüyor.")
        else:
            # Engel yoksa ileri git
            self.twist.linear.x = self.forward_speed
            self.twist.angular.z = 0.0
        
        self.cmd_vel_pub.publish(self.twist)
    
    def run(self):
        rate = rospy.Rate(10)  # 10Hz
        while not rospy.is_shutdown():
            rate.sleep()
            
if __name__ == '__main__':
    try:
        controller = AutonomousControl()
        controller.run()
    except rospy.ROSInterruptException:
        pass
