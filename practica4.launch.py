"""Simulación Gen3 y objetos de contacto de la práctica."""
import sys
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, str(Path(__file__).resolve().parent))
from escena import modelos_sdf


# Ángulos en radianes del Gen3. El eje +Z del efector apunta hacia el suelo.
POSICION_INICIAL = (0.0, 0.3299, 0.0, 1.6863, 0.0, 1.12539265, 0.0)


def urdf_de_gazebo(acciones, context):
    for timer in acciones:
        if not isinstance(timer, TimerAction):
            continue
        for nodo in timer.actions:
            if not (isinstance(nodo, Node) and nodo.node_package == "ros_gz_sim"
                    and nodo.node_executable == "create"):
                continue
            for argumento, valor in zip(nodo.cmd, nodo.cmd[1:]):
                if (len(argumento) == 1 and isinstance(argumento[0], TextSubstitution)
                        and argumento[0].text == "-file"):
                    return Path(perform_substitutions(context, valor))
    raise RuntimeError("No se encontró el URDF temporal que gen3_ft_sim entrega a Gazebo.")


def fijar_pose_inicial(archivo_urdf):
    robot = ET.parse(archivo_urdf).getroot()
    for indice, angulo in enumerate(POSICION_INICIAL, start=1):
        articulacion = f"joint_{indice}"
        valor = robot.find(f"./ros2_control/joint[@name='{articulacion}']/"
                           "state_interface[@name='position']/param[@name='initial_value']")
        if valor is None:
            raise RuntimeError(f"El URDF del Gen3 no tiene posición inicial para {articulacion}.")
        valor.text = str(angulo)

    descripcion = ET.tostring(robot, encoding="unicode")
    archivo_urdf.write_text(descripcion, encoding="utf-8")
    return descripcion


def preparar(context):
    paquete = Path(get_package_share_directory("gen3_ft_sim"))
    original = paquete / "worlds/gen3_ft_world.sdf"
    mundo = ET.parse(original)
    world = mundo.getroot().find("world")
    world.extend(modelos_sdf())

    temporal = tempfile.TemporaryDirectory(prefix="practica4_")
    archivo = Path(temporal.name) / "gen3_ft_world.sdf"
    mundo.write(archivo, encoding="utf-8", xml_declaration=True)

    # Reutiliza el lanzamiento instalado y su URDF temporal con sensor de muñeca.
    fuente = PythonLaunchDescriptionSource(str(paquete / "launch/gen3_ft_sim.launch.py"))
    descripcion = fuente.get_launch_description(context)
    for accion in descripcion.entities:
        if isinstance(accion, DeclareLaunchArgument):
            accion.execute(context)
    context.launch_configurations["use_force_torque"] = "true"
    resultado = []
    servidor = LaunchConfiguration("headless").perform(context).lower() == "true"
    for accion in descripcion.entities:
        if isinstance(accion, OpaqueFunction):
            acciones = accion.execute(context)
            descripcion_robot = fijar_pose_inicial(urdf_de_gazebo(acciones, context))
            for hija in acciones:
                if isinstance(hija, IncludeLaunchDescription) and dict(hija.launch_arguments).get("gz_args"):
                    hija = IncludeLaunchDescription(
                        hija.launch_description_source,
                        launch_arguments={"gz_args": f"-r {'-s ' if servidor else ''}{archivo}"}.items(),
                    )
                elif isinstance(hija, Node) and hija.node_package == "robot_state_publisher":
                    # El gestor de control y Gazebo deben recibir la misma descripción.
                    hija = Node(
                        package="robot_state_publisher",
                        executable="robot_state_publisher",
                        output="screen",
                        parameters=[{
                            "robot_description": ParameterValue(descripcion_robot, value_type=str),
                            "use_sim_time": True,
                        }],
                    )
                resultado.append(hija)

    def limpiar(_event, _context):
        temporal.cleanup()

    return [RegisterEventHandler(OnShutdown(on_shutdown=limpiar)), *resultado]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true",
                              description="Ejecutar Gazebo sin vista directa"),
        OpaqueFunction(function=preparar),
    ])
