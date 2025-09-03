import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
import board
import busio
import digitalio
import adafruit_lsm9ds1
import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R

class IMUPublisher(Node):
    def __init__(self):
        super().__init__('imu_node')

        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.mag_pub = self.create_publisher(MagneticField, 'imu/mag', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz

        # Configurar SPI
        spi = busio.SPI(board.SCK, board.MOSI, board.MISO)
        cs_ag = digitalio.DigitalInOut(board.D5)
        cs_m = digitalio.DigitalInOut(board.D6)
        self.sensor = adafruit_lsm9ds1.LSM9DS1_SPI(spi, cs_ag, cs_m)

        # Filtro de orientación
        self.ahrs = Madgwick()
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

        # Calibración de acelerómetro
        self.calibration_counter = 0
        self.calibration_samples = []
        self.acc_bias = np.zeros(3)
        self.calibrated = False

    def timer_callback(self):
        try:
            acc = list(self.sensor.acceleration)
            gyr = list(self.sensor.gyro)
            mag = list(self.sensor.magnetic)
        except Exception as e:
            self.get_logger().warn(f"Error leyendo IMU: {e}")
            return

        if acc is None or gyr is None or mag is None:
            self.get_logger().warn("Datos del IMU no válidos.")
            return

        acc = np.array(acc)
        gyr = np.radians(np.array(gyr))
        mag = np.array(mag)

        # Calibrar acelerómetro (solo una vez al inicio)
        if not self.calibrated:
            self.calibration_samples.append(acc)
            self.calibration_counter += 1
            if self.calibration_counter >= 100:
                self.acc_bias = np.mean(self.calibration_samples, axis=0)
                self.calibrated = True
                self.get_logger().info(f"Calibración completada. Bias: {self.acc_bias}")
            else:
                return  # Aún calibrando

        acc -= self.acc_bias  # Restar offset

        # Calcular orientación
        self.q = np.array(self.ahrs.updateMARG(q=self.q, acc=acc, gyr=gyr, mag=mag))
        rotation = R.from_quat([self.q[1], self.q[2], self.q[3], self.q[0]])
        roll, pitch, yaw = rotation.as_euler('xyz', degrees=True)
        yaw = (yaw + 360) % 360

        if 45 <= yaw < 135:
            direction = "Este"
        elif 135 <= yaw < 225:
            direction = "Sur"
        elif 225 <= yaw < 315:
            direction = "Oeste"
        else:
            direction = "Norte"

#        self.get_logger().info(
#           f"Yaw: {yaw:.1f}°, Dirección: {direction} | "
#          f"Acc(m/s²): X={acc[0]:.2f} Y={acc[1]:.2f} Z={acc[2]:.2f} | "
#            f"Giro(rad/s): X={gyr[0]:.3f} Y={gyr[1]:.3f} Z={gyr[2]:.3f} | "
#            f"Mag(µT): X={mag[0]:.2f} Y={mag[1]:.2f} Z={mag[2]:.2f}"
#        )

        # Publicar mensaje IMU
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = "imu_link"
        imu_msg.orientation.w = float(self.q[0])
        imu_msg.orientation.x = float(self.q[1])
        imu_msg.orientation.y = float(self.q[2])
        imu_msg.orientation.z = float(self.q[3])
        imu_msg.angular_velocity.x = float(gyr[0])
        imu_msg.angular_velocity.y = float(gyr[1])
        imu_msg.angular_velocity.z = float(gyr[2])
        imu_msg.linear_acceleration.x = float(acc[0])
        imu_msg.linear_acceleration.y = float(acc[1])
        imu_msg.linear_acceleration.z = float(acc[2])
        self.imu_pub.publish(imu_msg)

        # Publicar mensaje magnético
        mag_msg = MagneticField()
        mag_msg.header = imu_msg.header
        mag_msg.magnetic_field.x = float(mag[0]) * 1e-6
        mag_msg.magnetic_field.y = float(mag[1]) * 1e-6
        mag_msg.magnetic_field.z = float(mag[2]) * 1e-6
        self.mag_pub.publish(mag_msg)

def main(args=None):
    rclpy.init(args=args)
    node = IMUPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
