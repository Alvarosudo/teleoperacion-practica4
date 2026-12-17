#!/usr/bin/env python3
"""Teleoperación del Kinova Gen3 simulado con el PHANTOM Omni."""

import math
import time
from collections import deque

from escena import OBJETOS

import pygame
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import Twist, PoseStamped, Wrench, WrenchStamped
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64
import tf2_ros


GRIPPER_MAX_POSITION = 0.7
GRIPPER_MIN_COMMAND = 0.05
GRIPPER_MAX_COMMAND = 0.95
GRIPPER_PAD_FRAMES = ("left_inner_finger_pad", "right_inner_finger_pad")
GRIPPER_AXIS_LENGTH = 0.16  # m desde el centro de agarre
GRIPPER_FORWARD_COLOR = (110, 211, 255)
GRIPPER_OPENING_COLOR = (255, 215, 120)
CUBE_POSE_TOPIC = "/world/default/dynamic_pose/info"
CUBE_POSE_TIMEOUT = 2.0
CUBE_MODELS = {f"cubo_{name}": (name, size, color) for name, _, _, size, color in OBJETOS}
CUBE_VERTEX_SIGNS = (
    (-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
    (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1),
)
CUBE_FACES = (
    ((0, 3, 7, 4), (-1, 0, 0)), ((1, 2, 6, 5), (1, 0, 0)),
    ((0, 1, 5, 4), (0, -1, 0)), ((3, 2, 6, 7), (0, 1, 0)),
    ((0, 1, 2, 3), (0, 0, -1)), ((4, 5, 6, 7), (0, 0, 1)),
)
KEYBOARD_TRANSLATION = ((pygame.K_a, pygame.K_d), (pygame.K_s, pygame.K_w), (pygame.K_q, pygame.K_e))
KEYBOARD_ROTATION = ((pygame.K_j, pygame.K_l), (pygame.K_k, pygame.K_i), (pygame.K_u, pygame.K_m))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def q_normalize(q):
    n = math.sqrt(sum(v * v for v in q))
    if not math.isfinite(n) or n < 1e-12:
        raise ValueError("Cuaternion nulo")
    return tuple(v / n for v in q)


def q_conjugate(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def q_multiply(a, b):
    """Producto Hamilton: a * b. Cuaterniones en orden (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def q_error_rotation_vector(q_target, q_current):
    """
    Devuelve el vector eje*angulo que rota q_current hacia q_target.
    El error se expresa en el marco de referencia del objetivo/base.
    """
    q_err = q_multiply(q_target, q_conjugate(q_current))
    q_err = q_normalize(q_err)

    # Elegir la representacion de menor angulo.
    if q_err[3] < 0.0:
        q_err = tuple(-v for v in q_err)

    x, y, z, w = q_err
    w = clamp(w, -1.0, 1.0)
    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))

    if s < 1e-8 or angle < 1e-8:
        return (0.0, 0.0, 0.0)

    scale = angle / s
    return (x * scale, y * scale, z * scale)


def rotate_vector_by_quaternion(vector, q):
    """Rota un vector usando el cuaternion (x, y, z, w)."""
    x, y, z = vector
    qx, qy, qz, qw = q

    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)

    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


def swap_yz(vector):
    """Permutación PHANTOM ↔ Kinova para desplazamientos y fuerzas."""
    x, y, z = vector
    return x, z, y


class DelayLine:
    def __init__(self, delay):
        self.delay = delay
        self.pending = deque()
        self.latest = None

    def push(self, now, value):
        self.pending.append((now + self.delay, value))

    def read(self, now):
        while self.pending and self.pending[0][0] <= now:
            _, self.latest = self.pending.popleft()
        return self.latest

    def clear(self):
        self.pending.clear()
        self.latest = None


def limit_vector(vector, limit):
    magnitude = math.hypot(*vector)
    return tuple(value * limit / magnitude for value in vector) if magnitude > limit else vector


class PhantomKinovaTeleop(Node):
    def __init__(self):
        super().__init__("phantom_kinova_teleop")

        # ---------------- Parametros ROS ----------------
        input_mode = self.declare_parameter("input_mode", "phantom").value
        if input_mode not in ("phantom", "keyboard"):
            raise ValueError("input_mode debe ser 'phantom' o 'keyboard'")
        self.keyboard_mode = input_mode == "keyboard"
        self.declare_parameter("phantom_pose_topic", "/arm/measured_cp")
        self.declare_parameter("phantom_button_topic", "/arm/front")
        self.declare_parameter("phantom_gripper_button_topic", "/arm/back")
        self.declare_parameter("phantom_force_topic", "/arm/servo_cf")
        self.declare_parameter("kinova_twist_topic", "/tool_twist_vel")
        self.declare_parameter("gripper_topic", "/gripper_cmd")
        self.declare_parameter("wrist_ft_topic", "/wrist_ft")
        self.declare_parameter("joint_states_topic", "/joint_states")

        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("phantom_timeout", 0.25)
        self.declare_parameter("wrench_timeout", 0.25)
        self.declare_parameter("command_delay_ms", 0.0)
        self.declare_parameter("feedback_delay_ms", 0.0)
        self.declare_parameter("delay_aware", True)
        self.declare_parameter("joint_timeout", 0.3)
        self.declare_parameter("force_deadzone", 0.15)

        # Control cartesiano.
        self.declare_parameter("linear_gain", 1.0)
        self.declare_parameter("vertical_gain", 1.0)
        self.declare_parameter("max_linear_speed", 0.05)
        self.declare_parameter("deadzone", 0.005)
        self.declare_parameter("axis_x", 1.0)
        self.declare_parameter("axis_y", 1.0)
        self.declare_parameter("axis_z", 1.0)

        # Control de orientacion.
        self.declare_parameter("angular_gain", 1.5)          # 1/s
        self.declare_parameter("max_angular_speed", 0.5)     # rad/s
        self.declare_parameter("angular_deadzone", 0.02)     # rad

        # Velocidad de ajuste de la pinza con el teclado.
        self.declare_parameter("gripper_rate", 0.5)

        # Realimentacion de fuerza.
        self.declare_parameter("wrist_ft_frame", "bracelet_link")
        self.declare_parameter("phantom_frame", "arm")
        self.declare_parameter("force_scale", 0.5)
        self.declare_parameter("max_haptic_force", 2.0)

        # TF2 del Kinova.
        self.declare_parameter("robot_base_frame", "base_link")
        self.declare_parameter("robot_tool_frame", "end_effector_link")

        self.rate_hz = float(self.get_parameter("rate_hz").value)
        self.phantom_timeout = float(self.get_parameter("phantom_timeout").value)
        self.wrench_timeout = float(self.get_parameter("wrench_timeout").value)

        self.linear_gain = float(self.get_parameter("linear_gain").value)
        self.vertical_gain = float(self.get_parameter("vertical_gain").value)
        if not math.isfinite(self.vertical_gain) or self.vertical_gain <= 0.0:
            raise ValueError("vertical_gain debe ser un factor positivo y finito")
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.deadzone = float(self.get_parameter("deadzone").value)
        self.axis = (
            float(self.get_parameter("axis_x").value),
            float(self.get_parameter("axis_y").value),
            float(self.get_parameter("axis_z").value),
        )

        self.angular_gain = float(self.get_parameter("angular_gain").value)
        self.max_angular_speed = float(self.get_parameter("max_angular_speed").value)
        self.angular_deadzone = float(self.get_parameter("angular_deadzone").value)

        self.gripper_rate = float(self.get_parameter("gripper_rate").value)
        self.wrist_ft_frame = str(self.get_parameter("wrist_ft_frame").value)
        self.phantom_frame = str(self.get_parameter("phantom_frame").value)
        self.force_scale = float(self.get_parameter("force_scale").value)
        self.max_haptic_force = float(self.get_parameter("max_haptic_force").value)

        self.robot_base_frame = str(self.get_parameter("robot_base_frame").value)
        self.robot_tool_frame = str(self.get_parameter("robot_tool_frame").value)

        command_ms = self.get_parameter("command_delay_ms").value
        feedback_ms = self.get_parameter("feedback_delay_ms").value
        if not all(math.isfinite(ms) and 0 <= ms <= 2000 for ms in (command_ms, feedback_ms)):
            raise ValueError("Los retardos deben estar entre 0 y 2000 ms")
        self.command_delay = DelayLine(command_ms / 1000)
        self.feedback_delay = DelayLine(feedback_ms / 1000)
        self.delay_aware = self.get_parameter("delay_aware").value
        self.joint_timeout = self.get_parameter("joint_timeout").value
        self.force_deadzone = self.get_parameter("force_deadzone").value
        self.force_zero = (0.0, 0.0, 0.0)
        self.filtered_force = (0.0, 0.0, 0.0)
        self.haptic_force = (0.0, 0.0, 0.0)
        self.robot_ready = False
        self.gripper_initialized = False
        self.gripper_button_pressed = False
        self.gripper_release_pending = False
        self.gripper_button_topic = str(self.get_parameter("phantom_gripper_button_topic").value)

        # ---------------- Estado interno ----------------
        self.phantom_position = None
        self.phantom_orientation = None
        self.phantom_position_time = None
        self.phantom_reference = None
        self.phantom_orientation_reference = None

        self.robot_position = None
        self.robot_orientation = None
        self.grasp_position = None
        self.robot_orientation_reference = None
        self.robot_pose_stamp = None
        self.robot_pose_time = None

        self.wrist_wrench = None
        self.wrist_wrench_time = None

        self.joint_names = []
        self.joint_positions = []
        self.joint_state_time = None

        self.gripper = GRIPPER_MIN_COMMAND
        self.deadman = False
        self.deadman_calibrated = False
        self.motion_mode = "normal"
        self.last_loop_time = time.monotonic()
        self.last_tf_warning = 0.0

        # ---------------- Publishers/subscribers ----------------
        self.pub_twist = self.create_publisher(
            Twist, str(self.get_parameter("kinova_twist_topic").value), 10
        )
        self.pub_gripper = self.create_publisher(
            Float64, str(self.get_parameter("gripper_topic").value), 10
        )
        latest_sample = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_phantom_force = None
        if not self.keyboard_mode:
            self.pub_phantom_force = self.create_publisher(
                WrenchStamped, str(self.get_parameter("phantom_force_topic").value), 10
            )
            self.sub_phantom = self.create_subscription(
                PoseStamped, str(self.get_parameter("phantom_pose_topic").value),
                self.phantom_callback, latest_sample,
            )
            self.sub_button = self.create_subscription(
                Joy, str(self.get_parameter("phantom_button_topic").value), self.button_callback, 10,
            )
            # QoS volátil para procesar pulsaciones nuevas.
            self.sub_gripper_button = self.create_subscription(
                Joy, self.gripper_button_topic, self.gripper_button_callback, 10
            )
        self.sub_wrench = self.create_subscription(
            Wrench,
            str(self.get_parameter("wrist_ft_topic").value),
            self.wrench_callback,
            latest_sample,
        )
        self.sub_joints = self.create_subscription(
            JointState,
            str(self.get_parameter("joint_states_topic").value),
            self.joint_callback,
            latest_sample,
        )

        # ---------------- TF2 ----------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---------------- Pygame ----------------
        pygame.display.init()
        pygame.font.init()
        self.screen = pygame.display.set_mode((1100, 710))
        self.input_label = "Teclado" if self.keyboard_mode else "PHANTOM Omni"
        pygame.display.set_caption(f"Teleoperación {self.input_label} - Kinova Gen3")
        self.font = pygame.font.SysFont("DejaVu Sans Mono", 17)
        self.small_font = pygame.font.SysFont("DejaVu Sans Mono", 14)

        self.cube_pose_snapshot = None
        self.gazebo_pose_node = self.subscribe_to_gazebo()
        self.timer = self.create_timer(1.0 / self.rate_hz, self.control_loop)

        self.get_logger().info(f"Interfaz Kinova iniciada con {self.input_label}.")
        if self.keyboard_mode:
            self.get_logger().info("Mantén Espacio para mover el brazo. F/G abre/cierra la pinza.")
        else:
            self.get_logger().info(
                f"Botón frontal: mover | O: solo orientación | P: solo posición | "
                f"{self.gripper_button_topic}: abrir al pulsar y cerrar al soltar | Esc: salir"
            )

    def subscribe_to_gazebo(self):
        try:
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GazeboNode

            node = GazeboNode()
            if node.subscribe(Pose_V, CUBE_POSE_TOPIC, self.cube_pose_callback):
                return node
        except (ImportError, OSError, RuntimeError) as exc:
            self.get_logger().warning(f"Posiciones de cubos no disponibles en Gazebo Transport: {exc}")
            return None

        self.get_logger().warning(f"No se pudo suscribir a {CUBE_POSE_TOPIC} en Gazebo Transport.")
        return None

    # ---------------- Callbacks ----------------
    def cube_pose_callback(self, msg):
        poses = {}
        for pose in msg.pose:
            if pose.name not in CUBE_MODELS:
                continue
            p = pose.position
            xyz = (p.x, p.y, p.z)
            if not all(math.isfinite(value) for value in xyz):
                continue
            q = pose.orientation
            try:
                orientation = q_normalize((q.x, q.y, q.z, q.w))
            except ValueError:
                continue
            poses[pose.name] = (xyz, orientation)

        # Gazebo llama desde otro hilo. Publicar el mensaje completo con una sola asignación.
        self.cube_pose_snapshot = (time.monotonic(), poses)

    def phantom_callback(self, msg):
        p = msg.pose.position
        o = msg.pose.orientation

        self.phantom_position = (p.x, p.y, p.z)
        try:
            self.phantom_orientation = q_normalize((o.x, o.y, o.z, o.w))
        except ValueError:
            self.phantom_orientation = None

        self.phantom_position_time = time.monotonic()

    def button_callback(self, msg):

        # El topic /arm/front contiene un unico boton: buttons[0].
        pressed = bool(msg.buttons and msg.buttons[0] == 1)
        if pressed != self.deadman:
            self.deadman = pressed
            if not pressed:
                self.reset_motion_reference()
                self.publish_zero_twist()
                self.stop_haptics()

    def gripper_button_callback(self, msg):
        if not msg.buttons or msg.buttons[0] not in (0, 1):
            return
        pressed = msg.buttons[0] == 1
        if pressed != self.gripper_button_pressed:
            self.gripper_button_pressed = pressed
            self.gripper_release_pending = not pressed

    def wrench_callback(self, msg):
        force = (msg.force.x, msg.force.y, msg.force.z)
        if all(math.isfinite(value) for value in force):
            self.wrist_wrench = msg
            self.wrist_wrench_time = time.monotonic()

    def joint_callback(self, msg):
        self.joint_names = list(msg.name)
        self.joint_positions = list(msg.position)
        self.joint_state_time = time.monotonic()

    # ---------------- Utilidades ----------------
    def reset_motion_reference(self):
        self.deadman_calibrated = False
        self.phantom_reference = None
        self.phantom_orientation_reference = None
        self.robot_orientation_reference = None

    def publish_zero_twist(self):
        self.command_delay.clear()
        self.pub_twist.publish(Twist())

    def phantom_is_fresh(self):
        return (
            self.phantom_position is not None
            and all(math.isfinite(value) for value in self.phantom_position)
            and self.phantom_orientation is not None
            and self.phantom_position_time is not None
            and time.monotonic() - self.phantom_position_time <= self.phantom_timeout
        )

    def control_is_active(self):
        if self.keyboard_mode:
            return self.deadman and self.robot_ready
        return (
            self.deadman
            and self.robot_ready
            and self.phantom_is_fresh()
            and (self.motion_mode == "orientation" or self.deadman_calibrated)
        )

    def wrench_is_fresh(self):
        return (
            self.wrist_wrench is not None
            and self.wrist_wrench_time is not None
            and time.monotonic() - self.wrist_wrench_time <= self.wrench_timeout
        )

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.robot_base_frame,
                self.robot_tool_frame,
                Time()
            )
            t = transform.transform.translation
            q = transform.transform.rotation

            if self.keyboard_mode:
                # La marca de TF puede usar tiempo simulado. Medir su renovación en tiempo local.
                now = time.monotonic()
                stamp = (transform.header.stamp.sec, transform.header.stamp.nanosec)
                if stamp != self.robot_pose_stamp:
                    self.robot_pose_stamp = stamp
                    self.robot_pose_time = now
                if now - self.robot_pose_time > self.joint_timeout:
                    return False

            self.robot_position = (t.x, t.y, t.z)
            self.robot_orientation = q_normalize((q.x, q.y, q.z, q.w))
            self.grasp_position = self.get_grasp_position(Time.from_msg(transform.header.stamp))
            return True

        except (tf2_ros.TransformException, ValueError) as exc:
            now = time.monotonic()
            if now - self.last_tf_warning > 5.0:
                self.get_logger().warning(
                    f"No se encuentra TF {self.robot_base_frame} -> "
                    f"{self.robot_tool_frame}: {exc}"
                )
                self.last_tf_warning = now
            return False

    def get_grasp_position(self, stamp):
        # Los marcos del URDF están centrados en las dos almohadillas simétricas.
        try:
            left, right = (
                self.tf_buffer.lookup_transform(self.robot_base_frame, frame, stamp).transform.translation
                for frame in GRIPPER_PAD_FRAMES
            )
        except tf2_ros.TransformException:
            return None

        return ((left.x + right.x) / 2, (left.y + right.y) / 2, (left.z + right.z) / 2)

    def calibrate(self):
        """
        Empareja la pose actual del lapiz con la pose actual de la pinza.
        No se manda ningun movimiento durante la calibracion.
        """
        if not self.phantom_is_fresh() or not self.robot_ready:
            return False

        self.phantom_reference = self.phantom_position
        self.phantom_orientation_reference = self.phantom_orientation
        self.robot_orientation_reference = self.robot_orientation
        self.deadman_calibrated = True
        self.get_logger().info(
            "Calibracion completada: orientacion inicial del lapiz "
            "asociada a la orientacion actual de la pinza."
        )
        return True

    def button_publisher_connected(self):
        """Comprueba que el publicador del boton sigue conectado."""
        topic = str(self.get_parameter("phantom_button_topic").value)
        try:
            return len(self.get_publishers_info_by_topic(topic)) > 0
        except Exception:
            # Si no se puede consultar el grafo, no se inventa una desconexion.
            return True

    # ---------------- Control del robot ----------------
    def calculate_keyboard_twist(self, keys):
        twist = Twist()
        delay = self.command_delay.delay if self.delay_aware else 0.0
        if self.motion_mode != "orientation":
            speed = self.max_linear_speed / (1 + self.linear_gain * delay)
            direction = tuple(int(keys[positive]) - int(keys[negative])
                              for negative, positive in KEYBOARD_TRANSLATION)
            velocity = limit_vector(tuple(component * speed for component in direction), speed)
            twist.linear.x, twist.linear.y, twist.linear.z = velocity
        if self.motion_mode != "position":
            speed = self.max_angular_speed / (1 + self.angular_gain * delay)
            direction = tuple(int(keys[positive]) - int(keys[negative])
                              for negative, positive in KEYBOARD_ROTATION)
            velocity = limit_vector(tuple(component * speed for component in direction), speed)
            twist.angular.x, twist.angular.y, twist.angular.z = velocity
        return twist

    def calculate_robot_twist(self):
        twist = Twist()

        if not self.robot_ready or not self.phantom_is_fresh():
            self.deadman_calibrated = False
            return twist

        delay = self.command_delay.delay if self.delay_aware else 0.0
        if self.motion_mode == "orientation":
            # La orientación del lápiz se usa directamente como objetivo de giro.
            q_target = self.phantom_orientation
        else:
            if not self.deadman_calibrated:
                self.calibrate()
                return twist

            # Traslación relativa respecto a la posición del Phantom al calibrar.
            delta = [
                self.phantom_position[i] - self.phantom_reference[i]
                for i in range(3)
            ]
            delta = [0.0 if abs(value) < self.deadzone else value for value in delta]

            # Reducir la ganancia cuando hay órdenes de desplazamiento en tránsito.
            linear_gain = self.linear_gain / (1 + self.linear_gain * delay)
            velocity = [linear_gain * displacement * axis
                        for displacement, axis in zip(swap_yz(delta), self.axis)]
            velocity[2] *= self.vertical_gain
            twist.linear.x, twist.linear.y, twist.linear.z = limit_vector(
                velocity, self.max_linear_speed
            )
            if self.motion_mode == "position":
                return twist

            # Orientación relativa al par de poses capturado al pulsar el botón.
            q_rel = q_multiply(
                q_conjugate(self.phantom_orientation_reference), self.phantom_orientation
            )
            q_target = q_normalize(q_multiply(self.robot_orientation_reference, q_rel))

        rotation_error = q_error_rotation_vector(
            q_target, self.robot_orientation
        )
        angle_error = math.sqrt(sum(v * v for v in rotation_error))

        angular_velocity = (0.0, 0.0, 0.0)
        if angle_error >= self.angular_deadzone:
            angular_gain = self.angular_gain / (1 + self.angular_gain * delay)
            angular_velocity = limit_vector(tuple(
                angular_gain * component for component in rotation_error
            ), self.max_angular_speed)

        twist.angular.x = angular_velocity[0]
        twist.angular.y = angular_velocity[1]
        twist.angular.z = angular_velocity[2]
        return twist

    def update_gripper(self, dt, keys):
        if self.gripper_button_pressed and not self.count_publishers(self.gripper_button_topic):
            self.gripper_button_pressed = False
            self.gripper_release_pending = False
        if not self.robot_ready:
            self.gripper_initialized = False
            self.gripper_release_pending = False
            return
        if not self.gripper_initialized:
            joints = dict(zip(self.joint_names, self.joint_positions))
            if "finger_joint" not in joints:
                return
            self.gripper = clamp(
                joints["finger_joint"] / GRIPPER_MAX_POSITION, GRIPPER_MIN_COMMAND, GRIPPER_MAX_COMMAND
            )
            self.gripper_initialized = True
        if self.gripper_button_pressed or self.gripper_release_pending:
            self.gripper = GRIPPER_MIN_COMMAND if self.gripper_button_pressed else GRIPPER_MAX_COMMAND
            self.gripper_release_pending = False
        elif pygame.key.get_focused() and (keys[pygame.K_f] or keys[pygame.K_g]):
            direction = int(keys[pygame.K_g]) - int(keys[pygame.K_f])
            self.gripper += self.gripper_rate * dt * direction
        else:
            return
        self.gripper = clamp(self.gripper, GRIPPER_MIN_COMMAND, GRIPPER_MAX_COMMAND)
        self.pub_gripper.publish(Float64(data=self.gripper))

    def send_force(self, force):
        if self.pub_phantom_force is None:
            return
        output = WrenchStamped()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.phantom_frame
        output.wrench.force.x, output.wrench.force.y, output.wrench.force.z = force
        self.haptic_force = force
        self.pub_phantom_force.publish(output)

    def stop_haptics(self):
        self.feedback_delay.clear()
        self.filtered_force = (0.0, 0.0, 0.0)
        self.send_force(self.filtered_force)

    def publish_haptic_feedback(self, now, dt):
        if not self.control_is_active() or not self.wrench_is_fresh():
            self.stop_haptics()
            return

        # El sensor publica en el marco hijo de joint_7. La base del Kinova
        # y el PHANTOM se relacionan mediante el mismo mapa de ejes del control.
        try:
            transform = self.tf_buffer.lookup_transform(
                self.robot_base_frame, self.wrist_ft_frame, Time()
            )
            q = transform.transform.rotation
            quat = q_normalize((q.x, q.y, q.z, q.w))
        except (tf2_ros.TransformException, ValueError):
            self.stop_haptics()
            return

        raw = self.wrist_wrench.force
        force = rotate_vector_by_quaternion(tuple(
            value - zero for value, zero in zip((raw.x, raw.y, raw.z), self.force_zero)
        ), quat)
        force = swap_yz(value * axis * self.force_scale for value, axis in zip(force, self.axis))
        magnitude = math.hypot(*force)
        scale = max(0.0, 1 - self.force_deadzone / magnitude) if magnitude else 0.0
        self.feedback_delay.push(now, tuple(value * scale for value in force))
        target = self.feedback_delay.read(now) or (0.0, 0.0, 0.0)
        cutoff = 0.035 + (self.feedback_delay.delay if self.delay_aware else 0.0)
        alpha = -math.expm1(-dt / cutoff)
        target = limit_vector(target, self.max_haptic_force)
        self.filtered_force = tuple(
            current + alpha * (desired - current)
            for current, desired in zip(self.filtered_force, target)
        )
        self.send_force(self.filtered_force)

    def text(self, value, x, y, color=(230, 238, 246), small=False):
        font = self.small_font if small else self.font
        self.screen.blit(font.render(value, True, color), (x, y))

    def draw_gripper_axis(self, center, axis, color, side, scale_x, scale_y):
        x, y, z = axis
        vertical, normal = (z, -y) if side else (y, z)
        dx = x * GRIPPER_AXIS_LENGTH * scale_x
        dy = -vertical * GRIPPER_AXIS_LENGTH * scale_y
        length = math.hypot(dx, dy)
        cx, cy = center

        if length < 7:
            # Un eje casi perpendicular se ve de punta. El signo sigue siendo visible.
            clip = self.screen.get_clip()
            sx = cx - 12 if cx > clip.right - 20 else cx + 12
            sy = cy + 12 if cy < clip.top + 20 else cy - 12
            pygame.draw.circle(self.screen, color, (sx, sy), 5, 1)
            if normal > 0:
                pygame.draw.circle(self.screen, color, (sx, sy), 2)
            else:
                pygame.draw.line(self.screen, color, (sx - 2, sy - 2), (sx + 2, sy + 2), 1)
                pygame.draw.line(self.screen, color, (sx - 2, sy + 2), (sx + 2, sy - 2), 1)
            return

        tip_x, tip_y = cx + dx, cy + dy
        head = min(7, 0.45 * length)
        ux, uy = dx / length, dy / length
        neck_x, neck_y = tip_x - head * ux, tip_y - head * uy
        half_width = 0.58 * head
        pygame.draw.line(self.screen, color, center, (neck_x, neck_y), 2)
        pygame.draw.polygon(self.screen, color, (
            (tip_x, tip_y),
            (neck_x - half_width * uy, neck_y + half_width * ux),
            (neck_x + half_width * uy, neck_y - half_width * ux),
        ))

    def draw_cube(self, center, orientation, size, color, side, point):
        half = size / 2
        center_x, center_y, center_z = center

        def project(offset):
            x, y, z = rotate_vector_by_quaternion(offset, orientation)
            vertical = center_z + z if side else center_y + y
            return point(center_x + x, vertical)

        vertices = [project(tuple(half * sign for sign in signs)) for signs in CUBE_VERTEX_SIGNS]
        for indices, normal in CUBE_FACES:
            _, y, z = rotate_vector_by_quaternion(normal, orientation)
            facing = -y if side else z
            if facing <= 1e-8:
                continue
            face = [vertices[index] for index in indices]
            fill = tuple(round(channel * (0.28 + 0.34 * facing)) for channel in color)
            pygame.draw.polygon(self.screen, fill, face)
            pygame.draw.polygon(self.screen, color, face, 1)

        # La marca asimétrica distingue incluso giros que permutan las tres caras.
        marker = project((0.60 * half, 0.38 * half, 0.16 * half))
        pygame.draw.circle(self.screen, (17, 24, 34), marker, 3)
        pygame.draw.circle(self.screen, (240, 245, 255), marker, 2)
        horizontal, vertical = zip(*vertices)
        return min(horizontal), min(vertical), max(horizontal)

    def draw_scene(self, left, top, side, cube_poses, scene_status, gripper_axes=()):
        width, height = 520, 265
        scale_x, scale_y = 250, 145 if side else 250
        pygame.draw.rect(self.screen, (28, 38, 51), (left, top, width, height), border_radius=8)
        origin = (left + 224, top + (235 if side else 145))
        area = pygame.Rect(left + 8, top + 38, width - 16, height - 46)

        def point(x, vertical):
            return round(origin[0] + x * scale_x), round(origin[1] - vertical * scale_y)

        projection = "X/Z" if side else "X/Y"
        self.text(f"{projection} · {scene_status}", left + 14, top + 12)
        pygame.draw.line(self.screen, (93, 112, 132), (left + 20, origin[1]),
                         (left + width - 18, origin[1]))
        pygame.draw.line(self.screen, (93, 112, 132), (origin[0], top + 45),
                         (origin[0], top + height - 14))
        clip = self.screen.get_clip()
        self.screen.set_clip(area.clip(clip))
        min_x, max_x = ((edge - origin[0]) / scale_x for edge in (area.left, area.right))
        min_v, max_v = ((origin[1] - edge) / scale_y for edge in (area.bottom, area.top))
        for index, (model, (name, size, color)) in enumerate(CUBE_MODELS.items()):
            pose = cube_poses.get(model)
            if pose is None:
                continue
            center, orientation = pose
            x, y, z = center
            vertical = z if side else y
            radius = math.sqrt(3) * size / 2
            if not (min_x - radius <= x <= max_x + radius and min_v - radius <= vertical <= max_v + radius):
                continue
            cube_left, cube_top, cube_right = self.draw_cube(center, orientation, size, color, side, point)
            label_width, label_height = self.small_font.size(name)
            if side:
                # Escalonar las etiquetas del alzado, donde se pierde la separación en Y.
                label_x = clamp(cube_left + 3, area.left, area.right - label_width)
                label_y = cube_top - 17 - 16 * (index % 2)
            else:
                label_x = cube_right + 4
                if label_x + label_width > area.right:
                    label_x = cube_left - 4 - label_width
                label_y = cube_top + 4
            label_y = clamp(label_y, area.top, area.bottom - label_height)
            self.text(name, label_x, label_y, color, small=True)
        marker = None
        if self.robot_ready and self.grasp_position is not None:
            x, y, z = self.grasp_position
            px, py = point(x, z if side else y)
            if area.collidepoint(px, py):
                for axis, color in gripper_axes:
                    self.draw_gripper_axis((px, py), axis, color, side, scale_x, scale_y)
            marker = (clamp(px, area.left, area.right), clamp(py, area.top, area.bottom))
        self.screen.set_clip(clip)
        if marker is not None:
            pygame.draw.circle(self.screen, (240, 245, 255), marker, 5)

    def draw_interface(self, twist):
        self.screen.fill((17, 24, 34))
        active = self.control_is_active()
        self.text(f"{self.input_label}  /  Kinova Gen3", 24, 20)
        status = "CONTROL ACTIVO" if active else "CONTROL EN ESPERA"
        mode = {
            "normal": "MODO NORMAL",
            "orientation": "SOLO ORIENTACIÓN",
            "position": "SOLO POSICIÓN",
        }[self.motion_mode]
        self.text(f"{status} · {mode}", 24, 52,
                  (106, 224, 159) if active else (251, 183, 109))
        self.text("Azul · dirección de la pinza", 568, 8, GRIPPER_FORWARD_COLOR, small=True)
        self.text("Dorada · eje de las mordazas", 568, 25, GRIPPER_OPENING_COLOR, small=True)
        self.text("⊙ sale  ⊗ entra", 900, 25, small=True)

        def vector(label, values, units, y):
            self.text(label, 24, y, (156, 179, 201), small=True)
            data = "  ".join(f"{value:+.3f}" for value in values) if values is not None else "Sin datos recientes"
            self.text(f"{data} {units}" if values is not None else data, 24, y + 20)

        if self.keyboard_mode:
            hint = "Mantén Espacio para mover" if self.robot_ready else "Esperando datos del Kinova"
            self.text(hint, 24, 109)
        else:
            vector("PHANTOM XYZ (EJES DEL LÁPIZ)", self.phantom_position if self.phantom_is_fresh() else None, "m", 90)
        vector("CENTRO DE AGARRE XYZ", self.grasp_position if self.robot_ready else None, "m", 142)
        vector("VELOCIDAD LINEAL ENVIADA XYZ", (twist.linear.x, twist.linear.y, twist.linear.z), "m/s", 194)
        vector("VELOCIDAD ANGULAR ENVIADA XYZ", (twist.angular.x, twist.angular.y, twist.angular.z), "rad/s", 246)
        wrench = self.wrist_wrench if self.wrench_is_fresh() else None
        vector("FUERZA MEDIDA EN MUÑECA XYZ", (wrench.force.x, wrench.force.y, wrench.force.z) if wrench else None, "N", 298)
        if not self.keyboard_mode:
            vector("FUERZA ENVIADA AL PHANTOM XYZ", self.haptic_force, "N", 350)

        joints = dict(zip(self.joint_names, self.joint_positions)) if self.robot_ready else {}
        self.text("ARTICULACIONES KINOVA (rad)", 24, 406, (156, 179, 201), small=True)
        for i in range(1, 8):
            position = joints.get(f"joint_{i}")
            value = f"{position:+.3f}" if position is not None else "—"
            self.text(f"J{i}  {value}", 24 + ((i - 1) % 4) * 114, 432 + ((i - 1) // 4) * 26, small=True)
        gripper = f"{clamp(joints['finger_joint'] / GRIPPER_MAX_POSITION, 0, 1):.0%}" if "finger_joint" in joints else "Sin datos"
        self.text(f"Cierre medido de la pinza   {gripper}", 24, 491)
        delay_text = f"Retardo de mando {self.command_delay.delay * 1000:.0f} ms"
        if not self.keyboard_mode:
            delay_text += f"  /  fuerza {self.feedback_delay.delay * 1000:.0f} ms"
        self.text(delay_text, 24, 537, small=True)
        self.text(f"Ajuste por retardo {'activado' if self.delay_aware else 'desactivado'}", 24, 562, small=True)
        snapshot = self.cube_pose_snapshot
        cube_poses = {}
        if self.gazebo_pose_node is None:
            scene_status = "Gazebo Transport no disponible"
        elif snapshot is None:
            scene_status = "Esperando posiciones de Gazebo"
        elif time.monotonic() - snapshot[0] > CUBE_POSE_TIMEOUT:
            scene_status = "Sin posiciones recientes de Gazebo"
        else:
            cube_poses = snapshot[1]
            scene_status = f"Cubos en Gazebo ({len(cube_poses)}/{len(CUBE_MODELS)})"
        gripper_axes = ()
        if self.robot_ready and self.robot_orientation is not None:
            gripper_axes = (
                (rotate_vector_by_quaternion((0, 0, 1), self.robot_orientation), GRIPPER_FORWARD_COLOR),
                (rotate_vector_by_quaternion((1, 0, 0), self.robot_orientation), GRIPPER_OPENING_COLOR),
            )
        self.draw_scene(554, 45, False, cube_poses, scene_status, gripper_axes)
        self.draw_scene(554, 325, True, cube_poses, scene_status, gripper_axes)
        if self.keyboard_mode:
            self.text("Espacio · mantener para mover     Traslación XYZ · A/D S/W Q/E", 24, 612)
            self.text("Rotación XYZ · J/L K/I U/M     O · orientación     P · posición", 24, 640)
            self.text("F/G · abrir/cerrar pinza     Esc · salir", 24, 668, small=True)
        else:
            self.text("Frontal · mover     O · orientación     P · posición     Trasero · abrir/cerrar pinza", 24, 629)
            self.text("F/G · abrir/cerrar pinza     T · tarar fuerza en reposo y sin contacto     Esc · salir", 24, 661, small=True)
        pygame.display.flip()

    def control_loop(self):
        now = time.monotonic()
        dt = clamp(now - self.last_loop_time, 0.0, 0.1)
        self.last_loop_time = now
        self.robot_ready = (
            self.joint_state_time is not None and now - self.joint_state_time <= self.joint_timeout
            and self.get_robot_pose()
        )
        for event in pygame.event.get():
            if event.type == pygame.QUIT or (
                event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
            ):
                raise KeyboardInterrupt
            if self.keyboard_mode and (event.type == pygame.WINDOWFOCUSLOST or (
                event.type == pygame.KEYUP and event.key == pygame.K_SPACE
            )):
                self.deadman = False
                self.publish_zero_twist()
            if event.type != pygame.KEYDOWN:
                continue
            if self.keyboard_mode and event.key == pygame.K_SPACE:
                self.deadman = self.robot_ready and pygame.key.get_focused()
            elif event.key in (pygame.K_o, pygame.K_p):
                selected = "orientation" if event.key == pygame.K_o else "position"
                self.motion_mode = "normal" if self.motion_mode == selected else selected
                self.reset_motion_reference()
                self.publish_zero_twist()
            elif (event.key == pygame.K_t and not self.keyboard_mode
                  and not self.deadman and self.wrench_is_fresh()):
                force = self.wrist_wrench.force
                self.force_zero = (force.x, force.y, force.z)

        keys = pygame.key.get_pressed()
        if self.keyboard_mode:
            self.deadman = self.deadman and self.robot_ready and pygame.key.get_focused() and keys[pygame.K_SPACE]
        elif self.deadman and (not self.button_publisher_connected() or not self.phantom_is_fresh()):
            self.deadman = False
            self.deadman_calibrated = False

        self.update_gripper(dt, keys)

        twist = Twist()
        if self.deadman and self.robot_ready:
            command = self.calculate_keyboard_twist(keys) if self.keyboard_mode else self.calculate_robot_twist()
            self.command_delay.push(now, command)
            twist = self.command_delay.read(now) or twist
            self.pub_twist.publish(twist)
        else:
            self.deadman_calibrated = False
            self.publish_zero_twist()
        if not self.keyboard_mode:
            self.publish_haptic_feedback(now, dt)
        self.draw_interface(twist)

    def destroy_node(self):
        if rclpy.ok():
            self.publish_zero_twist()
            self.stop_haptics()
        if self.gazebo_pose_node is not None:
            self.gazebo_pose_node.unsubscribe(CUBE_POSE_TOPIC)
            self.gazebo_pose_node = None
        pygame.quit()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = PhantomKinovaTeleop()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
