#!/usr/bin/env python3
import rospy
import math
import numpy as np
from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import LaserScan

class NavigationControl:
    def __init__(self):
        rospy.init_node('navigation_control', anonymous=True)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.scan_sub = rospy.Subscriber('/scan', LaserScan, self.scan_callback)
        
        # Parametre ayarları
        self.min_obstacle_distance = 0.4  # Engel algılama mesafesi (metre)
        self.forward_speed = 0.5  # İleri hız
        self.turning_speed = 0.6  # Dönüş hızı
        self.stop_distance = 0.1  # Hedefe varış mesafesi
        
        # Robot durum değişkenleri
        self.goal = Point()
        self.current_position = Point()  # Basitleştirme için başlangıç (0,0) kabul ediliyor
        self.current_heading = 0.0  # radyan cinsinden
        self.obstacle_ranges = []
        self.obstacle_detected = False
        self.obstacle_direction = 0  # 1: sağ, -1: sol
        
        # PID kontrol parametreleri
        self.kp_distance = 0.6
        self.kp_angle = 1.0
        
        # Durum değişkenleri
        self.state = 'GET_GOAL'  # GET_GOAL, MOVE_TO_GOAL, OBSTACLE_AVOIDANCE
        
        rospy.loginfo("Navigasyon kontrolü başlatıldı.")
        
    def scan_callback(self, scan_data):
        # Lidar verisini işle
        self.obstacle_ranges = []
        angle_min = scan_data.angle_min
        angle_increment = scan_data.angle_increment
        
        # Ön taraftaki engellerle ilgili veri toplama (±60 derece)
        for i, distance in enumerate(scan_data.ranges):
            angle = angle_min + (i * angle_increment)
            # -60 ile +60 derece arasındaki verileri kontrol et
            if abs(angle) < math.pi/3 and not math.isnan(distance) and not math.isinf(distance):
                self.obstacle_ranges.append((angle, distance))
        
        # Engel kontrolü
        self.obstacle_detected = False
        if self.obstacle_ranges:
            # En yakın engeli bul
            min_distance = min([distance for _, distance in self.obstacle_ranges])
            if min_distance < self.min_obstacle_distance:
                self.obstacle_detected = True
                
                # Engelin yönünü belirle (pozitif açı sol taraf, negatif açı sağ taraf)
                avg_angle = np.mean([angle for angle, distance in self.obstacle_ranges 
                                    if distance < self.min_obstacle_distance])
                self.obstacle_direction = -1 if avg_angle < 0 else 1
    
    def get_goal_from_user(self):
        while not rospy.is_shutdown() and self.state == 'GET_GOAL':
            try:
                print("\nHedef konumu girin (x,y formatında):")
                goal_input = input()
                x, y = map(float, goal_input.split(','))
                self.goal.x = x
                self.goal.y = y
                self.state = 'MOVE_TO_GOAL'
                rospy.loginfo(f"Hedef konum: ({self.goal.x}, {self.goal.y})")
                return
            except ValueError:
                print("Hatalı giriş! Lütfen x,y formatında sayıları virgülle ayırarak girin.")
    
    def calculate_distance_to_goal(self):
        return math.sqrt(pow(self.goal.x - self.current_position.x, 2) + 
                        pow(self.goal.y - self.current_position.y, 2))
    
    def calculate_heading_to_goal(self):
        return math.atan2(self.goal.y - self.current_position.y, 
                         self.goal.x - self.current_position.x)
    
    def fix_angle_difference(self, angle_difference):
        # Açı farkını -pi ile pi arasında normalize et
        while angle_difference > math.pi:
            angle_difference -= 2*math.pi
        while angle_difference < -math.pi:
            angle_difference += 2*math.pi
        return angle_difference
    
    def update_position(self, twist, dt):
        # Basit bir hareket modeli (gerçek sistemde odometre veya SLAM kullanılabilir)
        dist = twist.linear.x * dt
        angle = twist.angular.z * dt
        
        # Güncel başlık açısını güncelle
        self.current_heading += angle
        self.current_heading = self.fix_angle_difference(self.current_heading)
        
        # Konumu güncelle
        self.current_position.x += dist * math.cos(self.current_heading)
        self.current_position.y += dist * math.sin(self.current_heading)
    
    def navigate(self):
        rate = rospy.Rate(10)  # 10 Hz
        last_time = rospy.Time.now().to_sec()
        
        while not rospy.is_shutdown():
            if self.state == 'GET_GOAL':
                self.get_goal_from_user()
            
            elif self.state == 'MOVE_TO_GOAL' or self.state == 'OBSTACLE_AVOIDANCE':
                current_time = rospy.Time.now().to_sec()
                dt = current_time - last_time
                last_time = current_time
                
                # Kontrol komutları
                twist = Twist()
                
                # Hedefe olan mesafe
                distance_to_goal = self.calculate_distance_to_goal()
                
                if distance_to_goal < self.stop_distance:
                    # Hedefe ulaşıldı
                    twist.linear.x = 0
                    twist.angular.z = 0
                    self.cmd_vel_pub.publish(twist)
                    rospy.loginfo("Hedefe ulaşıldı!")
                    self.state = 'GET_GOAL'  # Yeni hedef iste
                    
                elif self.obstacle_detected and self.state != 'OBSTACLE_AVOIDANCE':
                    # Engel algılandı, kaçınma moduna geç
                    self.state = 'OBSTACLE_AVOIDANCE'
                    rospy.loginfo("Engel algılandı, kaçınma moduna geçiliyor.")
                    
                elif self.state == 'OBSTACLE_AVOIDANCE':
                    if not self.obstacle_detected:
                        # Engel artık yok, hedefe dön
                        self.state = 'MOVE_TO_GOAL'
                        rospy.loginfo("Engel aşıldı, hedefe dönülüyor.")
                    else:
                        # Engellerden kaçınma
                        twist.linear.x = self.forward_speed * 0.5  # Yavaşla
                        twist.angular.z = self.turning_speed * self.obstacle_direction
                        rospy.loginfo(f"Engelden kaçınılıyor ({self.obstacle_direction} yönünde).")
                
                elif self.state == 'MOVE_TO_GOAL':
                    # Hedefe yönelme
                    desired_heading = self.calculate_heading_to_goal()
                    angle_difference = self.fix_angle_difference(desired_heading - self.current_heading)
                    
                    if abs(angle_difference) > 0.1:  # Yaklaşık 5.7 derece
                        # Önce dön
                        twist.linear.x = 0
                        twist.angular.z = self.kp_angle * angle_difference
                    else:
                        # Hedefe doğru ilerle
                        twist.linear.x = min(self.kp_distance * distance_to_goal, self.forward_speed)
                        twist.angular.z = self.kp_angle * angle_difference
                
                # Komutu yayınla
                self.cmd_vel_pub.publish(twist)
                
                # Basit hareket simülasyonu (gerçek sistemde gerekli değil)
                self.update_position(twist, dt)
                
                # Güncel durum bilgisini yazdır
                if rospy.Time.now().to_sec() - last_time > 1.0:  # Saniyede bir
                    rospy.loginfo(f"Konum: ({self.current_position.x:.2f}, {self.current_position.y:.2f}), " +
                                 f"Hedefe: {distance_to_goal:.2f}m")
            
            rate.sleep()

if __name__ == '__main__':
    try:
        navigator = NavigationControl()
        navigator.navigate()
    except rospy.ROSInterruptException:
        pass
