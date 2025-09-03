import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import RPi.GPIO as GPIO
import time

GPIO.setmode(GPIO.BCM)

GPIO_TRIGGER = 27
GPIO_ECHO = 17

GPIO.setup(GPIO_TRIGGER, GPIO.OUT)
GPIO.setup(GPIO_ECHO, GPIO.IN)

def distance():
    GPIO.output(GPIO_TRIGGER, True)
    time.sleep(0.00001)
    GPIO.output(GPIO_TRIGGER, False)

    StartTime = time.time()
    StopTime = time.time()

    # Espera inicio pulso echo
    while GPIO.input(GPIO_ECHO) == 0:
        StartTime = time.time()

    # Espera fin pulso echo
    while GPIO.input(GPIO_ECHO) == 1:
        StopTime = time.time()

    TimeElapsed = StopTime - StartTime
    dist = (TimeElapsed * 34300) / 2

    return dist

class SensorUltrasonidos(Node):
    def __init__(self):
        super().__init__('sensor_ultrasonidos')
        self.publisher = self.create_publisher(Float32, 'distance', 10)
        self.timer = self.create_timer(0.2, self.timer_callback)  # 5Hz para mayor rapidez

    def timer_callback(self):
        dist = distance()
        if dist >= 0:
            msg = Float32()
            msg.data = dist
            self.publisher.publish(msg)	
#	 self.get_logger().info(f'Distancia medida: {dist:.1f} cm')
        else:
            self.get_logger().warn('Distancia negativa descartada.')

def main(args=None):
    rclpy.init(args=args)
    node = SensorUltrasonidos()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        GPIO.cleanup()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
