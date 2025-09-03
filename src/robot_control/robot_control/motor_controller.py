import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String
from periphery import I2C
import threading

class MotorController(Node):
    def __init__(self):
        super().__init__('motor_controller')
        self.distance_threshold = 30.0  # cm
        self.obstaculo_cerca = False
        self.current_command = 'x'  # empezamos parados

        self.i2c = I2C("/dev/i2c-1")
        self.addr = 0x08  # Dirección del Arduino

        self.comandos = {
            "w": "F",  # Adelante
            "s": "B",  # Atrás
            "a": "L",  # Izquierda
            "d": "R",  # Derecha
            "x": "S",  # Parar
        }

        self.subscription_distance = self.create_subscription(
            Float32,
            'distance',
            self.distance_callback,
            10
        )
        
        # Suscripción para comandos automáticos desde cámara o nodo externo
        self.subscription_auto_cmd = self.create_subscription(
            String,
            '/control_motores',
            self.auto_command_callback,
            10
        )

        self.get_logger().info('Nodo motor_controller iniciado. Comandos: w,s,a,d,x,q')

    def send_command(self, cmd):
        if cmd not in self.comandos:
            self.get_logger().warn(f'Comando inválido: {cmd}')
            return
        if cmd == self.current_command:
            # No reenviar el mismo comando para evitar spam
            return
        byte_cmd = self.comandos[cmd].encode('utf-8')
        mensaje = [I2C.Message(byte_cmd)]
        self.i2c.transfer(self.addr, mensaje)
        self.get_logger().info(f'Comando enviado: {cmd}')
        self.current_command = cmd

    def distance_callback(self, msg):
        distancia = msg.data
        if distancia <= 0:
            self.get_logger().warn(f'Ignorando distancia no válida: {distancia:.1f} cm')
            return

        if distancia < self.distance_threshold:
            if not self.obstaculo_cerca:
                self.get_logger().warn(f'Obstáculo detectado a {distancia:.1f} cm. Parando motores.')
                self.send_command('x')
            self.obstaculo_cerca = True
        else:
            if self.obstaculo_cerca:
                self.get_logger().info(f'Distancia segura {distancia:.1f} cm. Puede moverse.')
            self.obstaculo_cerca = False

    def auto_command_callback(self, msg):
        cmd = msg.data.lower()
        if cmd in self.comandos:
            if self.obstaculo_cerca and cmd != 'x':
                self.get_logger().info('Movimiento bloqueado por obstáculo cercano. No se envía comando automático.')
            else:
                self.send_command(cmd)
        else:
            self.get_logger().info(f'Comando automático inválido recibido: {cmd}')

    def input_thread(self):
        while rclpy.ok():
            tecla = input("Comando: ").lower()
            if tecla == 'q':
                self.get_logger().info("Saliendo...")
                rclpy.shutdown()
                break
            if tecla in self.comandos:
                if self.obstaculo_cerca and tecla != 'x':
                    self.get_logger().info('Movimiento bloqueado por obstáculo cercano. No se envía comando.')
                else:
                    self.send_command(tecla)
            else:
                self.get_logger().info('Comando inválido.')

    def run(self):
        input_t = threading.Thread(target=self.input_thread, daemon=True)
        input_t.start()

        rclpy.spin(self)

        # Al salir:
        self.i2c.close()
        input_t.join()

def main(args=None):
    rclpy.init(args=args)
    motor_controller = MotorController()
    motor_controller.run()
    motor_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
