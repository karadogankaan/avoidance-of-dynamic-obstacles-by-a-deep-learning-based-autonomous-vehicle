#!/usr/bin/env python3
import rospy
import RPi.GPIO as GPIO
from geometry_msgs.msg import Twist

# GPIO pinleri
ENA = 12  # Sol motor PWM
IN1 = 16  # Sol motor ileri
IN2 = 18  # Sol motor geri (bu projede kullanılmıyor)
ENB = 13  # Sağ motor PWM
IN3 = 22  # Sağ motor ileri
IN4 = 24  # Sağ motor geri (bu projede kullanılmıyor)

# PWM frekansı
PWM_FREQ = 100
# Varsayılan hız (0-100)
DEFAULT_SPEED = 70

class MotorDriver:
    def __init__(self):
        # ROS node başlatma
        rospy.init_node('motor_driver', anonymous=True)
        
        # GPIO ayarları
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        GPIO.setup(ENA, GPIO.OUT)
        GPIO.setup(IN1, GPIO.OUT)
        GPIO.setup(IN2, GPIO.OUT)
        GPIO.setup(ENB, GPIO.OUT)
        GPIO.setup(IN3, GPIO.OUT)
        GPIO.setup(IN4, GPIO.OUT)
        
        # PWM nesnelerini oluştur
        self.pwm_left = GPIO.PWM(ENA, PWM_FREQ)
        self.pwm_right = GPIO.PWM(ENB, PWM_FREQ)
        
        # PWM başlat
        self.pwm_left.start(0)
        self.pwm_right.start(0)
        
        # Motoru ileri yönde ayarla (sadece ileri gidiyor)
        GPIO.output(IN1, GPIO.HIGH)
        GPIO.output(IN2, GPIO.LOW)
        GPIO.output(IN3, GPIO.HIGH)
        GPIO.output(IN4, GPIO.LOW)
        
        # ROS abone ol
        self.cmd_vel_sub = rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        
        rospy.loginfo("Motor sürücü başlatıldı")
        
    def cmd_vel_callback(self, msg):
        # Linear x = ileri/geri hız
        # Angular z = dönüş hızı
        linear_x = msg.linear.x
        angular_z = msg.angular.z
        
        # Hız değerlerini hesapla
        if linear_x >= 0:  # Sadece ileri hareket
            # Dönüş açısına göre motor hızlarını ayarla
            left_speed = DEFAULT_SPEED
            right_speed = DEFAULT_SPEED
            
            if angular_z > 0:  # Sola dön
                right_speed = DEFAULT_SPEED
                left_speed = max(0, DEFAULT_SPEED - abs(angular_z * 50))
            elif angular_z < 0:  # Sağa dön
                left_speed = DEFAULT_SPEED
                right_speed = max(0, DEFAULT_SPEED - abs(angular_z * 50))
            
            # Düz ileri için her iki motor aynı hızda
            self.pwm_left.ChangeDutyCycle(left_speed * linear_x)
            self.pwm_right.ChangeDutyCycle(right_speed * linear_x)
        else:
            # Durma (geri hareket yok)
            self.pwm_left.ChangeDutyCycle(0)
            self.pwm_right.ChangeDutyCycle(0)
        
    def stop(self):
        self.pwm_left.ChangeDutyCycle(0)
        self.pwm_right.ChangeDutyCycle(0)
        GPIO.cleanup()
        
if __name__ == '__main__':
    try:
        driver = MotorDriver()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        GPIO.cleanup()
