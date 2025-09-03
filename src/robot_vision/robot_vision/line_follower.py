import rclpy 
from rclpy.node import Node
from std_msgs.msg import String, Int32  # suscripción a /tr_rob1
import cv2
import numpy as np
import os
import time
import pandas as pd  # para leer Excel

# === Mapeo y función resolver para dirección de salida ===
angles = {"w": 0, "d": 90, "s": 180, "a": 270}

def resolver(x, y):
    # x: letra previa, y: letra actual
    if x == y:
        return "w"
    if (x == "w" and y == "s") or (x == "s" and y == "w"):
        return "s"
    if (x == "a" and y == "d") or (x == "d" and y == "a"):
        return "s"
    if x == "w":
        return y
    diff = (angles[y] - angles[x]) % 360
    if diff == 90:
        return "d"
    elif diff == 270:
        return "a"
    else:
        return "s"

class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')
        self.publisher_ = self.create_publisher(String, 'control_motores', 10)
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz
        self.cap = cv2.VideoCapture(0)

        # --- Suscripción a /tr_rob1 (espera un número) ---
        self.tr_rob1_value = None
        self.sub_tr_rob1 = self.create_subscription(
            Int32, '/tr_rob1', self.tr_rob1_callback, 10
        )

        # --- Publicador a /int_rob1 (publicar el mismo número leído) ---
        self.pub_int_rob1 = self.create_publisher(Int32, '/int_rob1', 10)

        # --- Leer Direcciones.xlsx (1 fila, 158 columnas con w/a/s/d) ---
        try:
            here = os.path.dirname(os.path.abspath(__file__))
            excel_path = os.path.join(here, 'Direcciones.xlsx')
            df = pd.read_excel(excel_path, header=None)
            self.dir_map = df.iloc[0].tolist()  # lista de letras por columna
            # (silenciado) self.get_logger().info(f'Direcciones.xlsx cargado: {len(self.dir_map)} columnas')
        except Exception as e:
            self.get_logger().error(f'Error cargando Direcciones.xlsx: {e}')
            self.dir_map = None

        # --- Variables para guardar valores previo y actual del topic ---
        self.tr_value_prev = None
        self.tr_value_curr = None

        self.turn_step = 0
        self.last_direction = 'd'
        self.optical_offset = 25
        self.dead_zone = 60

        self.turn_pulse_every = 12
        self.search_pulse_every = 6

        self.start_time = time.time()

        self.intersection_seen = False
        self.waiting_manual = False
        self.manual_mode = None  # 'a' o 'd' cuando se gira tras intersección
        self.manual_min_duration = 0.6  # duración mínima por defecto para a/d

        # --- Espera de cambio/paro tras publicar en /int_rob1 ---
        self.await_change_after_int = False
        self.await_change_baseline = None
        self.last_tr_msg_time = None
        self.tr_idle_timeout = 1.0  # s sin recibir /tr_rob1 = “dejó de publicar”
        self.pending_salida = None  # salida calculada a aplicar automáticamente

        # --- Supresión de detección de intersecciones tras introducir w/a/s/d ---
        self.intersection_suppress_duration = 1.0  # segundos
        self.suppress_intersections_until = 0.0

    # --- Callback del tópico /tr_rob1 ---
    def tr_rob1_callback(self, msg: Int32):
        self.tr_rob1_value = msg.data
        self.last_tr_msg_time = time.time()

    # --- Helper: obtener letra para un índice de columna (ÍNDICE 1-BASED) ---
    def _lookup_dir(self, idx):
        if idx is None or self.dir_map is None:
            return None
        try:
            i = int(idx)
        except Exception:
            return None
        if 1 <= i <= len(self.dir_map):
            return str(self.dir_map[i - 1])
        return None

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('No se pudo leer de la cámara.')
            return

        # --- NO AVANZAR: hasta que pasen 3s y llegue un número por /tr_rob1 ---
        if (time.time() - self.start_time < 3.0) or (self.tr_rob1_value is None):
            return

        height, width, _ = frame.shape
        roi_height = 100
        roi = frame[height - roi_height:height, 0:width]

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 60, 255, cv2.THRESH_BINARY_INV)

        # Detección de intersección
        white_pixels = cv2.countNonZero(thresh)
        total_pixels = thresh.shape[0] * thresh.shape[1]
        white_ratio = white_pixels / total_pixels

        # --- Espera de cambio o paro en /tr_rob1 para aplicar salida automáticamente ---
        if self.await_change_after_int:
            changed = (self.tr_rob1_value != self.await_change_baseline)
            stopped = (self.last_tr_msg_time is not None) and ((time.time() - self.last_tr_msg_time) > self.tr_idle_timeout)
            if not (changed or stopped):
                # sigue esperando, parado
                msg = String(); msg.data = 'x'
                self.publisher_.publish(msg)
                return
            # aplicar la salida almacenada automáticamente (sin preguntar)
            salida = self.pending_salida
            if salida in ('a', 'd', 's'):
                self.waiting_manual = True
                self.turn_step = 0
                self.manual_start_time = time.time()
                if salida == 'a':
                    self.manual_mode = 'a'
                    self.manual_min_duration = 0.6
                elif salida == 'd':
                    self.manual_mode = 'd'
                    self.manual_min_duration = 0.6
                elif salida == 's':
                    # 's' = atrás: mismo comando 'd' pero 1.0 s para aproximar 180°
                    self.manual_mode = 'd'
                    self.manual_min_duration = 1.0
                # activar supresión de intersecciones durante 1s tras iniciar el giro manual
                self.suppress_intersections_until = time.time() + self.intersection_suppress_duration
                # publica el primer tick del manual
                msg = String(); msg.data = self.manual_mode
                self.publisher_.publish(msg)
            else:
                # salida == 'w' u otra: no manual, continuar seguimiento normal
                self.waiting_manual = False
                self.manual_mode = None
                # activar supresión de intersecciones durante 1s tras 'w'
                if salida == 'w':
                    self.suppress_intersections_until = time.time() + self.intersection_suppress_duration
            # limpiar estado de espera
            self.await_change_after_int = False
            self.await_change_baseline = None
            self.pending_salida = None
            return

        if self.waiting_manual:
            if self.manual_mode:
                elapsed = time.time() - self.manual_start_time
                # Ignorar línea durante la duración mínima configurada (0.6s para a/d, 1.0s para s/atrás)
                if elapsed > self.manual_min_duration and white_ratio > 0.02:
                    self.get_logger().info("Línea detectada, saliendo del modo manual.")
                    self.manual_mode = None
                    self.waiting_manual = False
                    return
                # En modo manual, pulso continuo (cada ciclo)
                if self.turn_step % 1 == 0:
                    cmd = self.manual_mode
                else:
                    cmd = 'x'
                self.turn_step += 1

                msg = String()
                msg.data = cmd
                self.publisher_.publish(msg)
                self.get_logger().info(f'[MANUAL] Publicado comando: {cmd}')
                return

            key = input("Cruce detectado. Introduce dirección (w seguir, a izquierda, d derecha, s atrás): ")
            if key == 'w':
                self.waiting_manual = False
                # supresión de intersecciones 1s tras 'w'
                self.suppress_intersections_until = time.time() + self.intersection_suppress_duration
            elif key == 'a':
                self.manual_mode = 'a'
                self.turn_step = 0
                self.manual_start_time = time.time()
                self.manual_min_duration = 0.6
                # supresión de intersecciones 1s tras iniciar giro
                self.suppress_intersections_until = time.time() + self.intersection_suppress_duration
            elif key == 'd':
                self.manual_mode = 'd'
                self.turn_step = 0
                self.manual_start_time = time.time()
                self.manual_min_duration = 0.6
                # supresión de intersecciones 1s tras iniciar giro
                self.suppress_intersections_until = time.time() + self.intersection_suppress_duration
            elif key == 's':
                # atrás: mismo comando 'd' pero 1.0s para aproximar 180°
                self.manual_mode = 'd'
                self.turn_step = 0
                self.manual_start_time = time.time()
                self.manual_min_duration = 1.0
                # supresión de intersecciones 1s tras iniciar giro
                self.suppress_intersections_until = time.time() + self.intersection_suppress_duration
            return

        # --- SUPRESIÓN: si estamos dentro de la ventana, no marcar intersección ---
        if time.time() < self.suppress_intersections_until:
            self.intersection_seen = False
        else:
            if white_ratio > 0.3:
                self.intersection_seen = True
            elif self.intersection_seen:
                # (silenciado) self.get_logger().info("Cruce terminado. Robot detenido esperando dirección.")

                # --- Guardar valores y letras del Excel ---
                self.tr_value_prev = self.tr_value_curr
                self.tr_value_curr = self.tr_rob1_value
                prev_letter = self._lookup_dir(self.tr_value_prev)
                curr_letter = self._lookup_dir(self.tr_value_curr)

                # === Interpretación: si X (prev_letter) es nulo, tomar 's' ===
                salida = None
                if curr_letter is not None:
                    x_for_resolver = prev_letter if prev_letter is not None else 's'
                    salida = resolver(x_for_resolver, curr_letter)

                # (silenciado) Log detallado de previo/actual/salida
                # self.get_logger().info(f"Valores /tr_rob1 -> previo: {self.tr_value_prev} ({prev_letter}), actual: {self.tr_value_curr} ({curr_letter}), salida: {salida}")

                # === Publicar el mismo número leído en /tr_rob1 hacia /int_rob1 ===
                try:
                    out_msg = Int32()
                    out_msg.data = int(self.tr_value_curr) if self.tr_value_curr is not None else 0
                    self.pub_int_rob1.publish(out_msg)
                    # (silenciado) self.get_logger().info(f"Publicado en /int_rob1: {out_msg.data}")
                except Exception as e:
                    self.get_logger().error(f'Error publicando en /int_rob1: {e}')

                # Mensaje resumido según la salida
                if salida in ('w', 'a', 'd', 's'):
                    if salida == 'w':
                        resumen = "En la intersección se ha continuado recto."
                    elif salida == 'a':
                        resumen = "En la intersección se ha girado a la izquierda."
                    elif salida == 'd':
                        resumen = "En la intersección se ha girado a la derecha."
                    else:  # 's'
                        resumen = "En la intersección se ha cambiado de sentido."
                    self.get_logger().info(resumen)
                else:
                    # En caso de no poder determinar salida
                    self.get_logger().info("En la intersección se ha realizado una maniobra.")

                # === Si número actual == número previo, volver al estado de espera ===
                if self.tr_value_prev is not None and self.tr_value_curr == self.tr_value_prev:
                    stop = String(); stop.data = 'x'
                    self.publisher_.publish(stop)
                    self.get_logger().info("Trayectoria terminada (mismo número previo y actual). Volviendo a espera de /tr_rob1...")
                    self.tr_rob1_value = None      # obliga a esperar nuevo mensaje en /tr_rob1
                    self.waiting_manual = False    # no entrar en modo manual
                    self.manual_mode = None
                    self.intersection_seen = False
                    self.await_change_after_int = False
                    self.await_change_baseline = None
                    self.pending_salida = None
                    return

                # --- Esperar cambio/paro de /tr_rob1 y aplicar salida automáticamente ---
                self.await_change_after_int = True
                self.await_change_baseline = self.tr_value_curr
                self.pending_salida = salida
                msg = String(); msg.data = 'x'
                self.publisher_.publish(msg)
                return

        moments = cv2.moments(thresh)
        cmd = 'x'

        if moments['m00'] > 0:
            cx = int(moments['m10'] / moments['m00'])
            center = (width // 2) + self.optical_offset
            error = cx - center

        # (resto sin cambios)
            if abs(error) < self.dead_zone:
                self.turn_step = 0
                if time.time() - self.start_time >= 3.0:
                    cmd = 'w'
            else:
                self.last_direction = 'a' if error < 0 else 'd'
                if self.turn_step % self.turn_pulse_every == 0 and time.time() - self.start_time >= 3.0:
                    cmd = self.last_direction
                else:
                    cmd = 'x'
                self.turn_step += 1
        else:
            if time.time() - self.start_time >= 3.0:
                opposite = 'a' if self.last_direction == 'd' else 'd'
                if self.turn_step % self.search_pulse_every == 0:
                    cmd = opposite
                else:
                    cmd = 'x'
                self.turn_step += 1
            else:
                cmd = 'x'

        # Visualización
        cv2.circle(roi, (int((width // 2) + self.optical_offset), int(roi_height / 2)), 5, (0, 255, 0), -1)
        cv2.line(roi, ((width // 2), 0), ((width // 2), roi_height), (255, 0, 0), 1)
        cv2.line(roi, ((width // 2) + self.optical_offset, 0), ((width // 2) + self.optical_offset, roi_height), (255, 0, 0), 1)

        msg = String()
        msg.data = cmd
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publicado comando: {cmd}')
        
        if os.environ.get('DISPLAY', '') != '':
            cv2.imshow("Thresh", thresh)
            cv2.imshow("ROI", roi)
            cv2.waitKey(1)

    def destroy_node(self):
        # Al detener el nodo, publica 'x' para frenar motores
        stop_msg = String()
        stop_msg.data = 'x'
        self.publisher_.publish(stop_msg)
        self.get_logger().info('Publicando x antes de cerrar.')
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupción por teclado. Deteniendo robot...")
        node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
