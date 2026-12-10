"""Añade los cubos de la práctica al Gazebo que ya está en ejecución."""

import json
import re
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

from escena import OBJETOS, modelos_sdf


def servicio(nombre, tipo_peticion, tipo_respuesta, peticion=""):
    return subprocess.run(
        [
            "gz", "service", "-s", f"/world/default/{nombre}",
            "--reqtype", tipo_peticion, "--reptype", tipo_respuesta,
            "--timeout", "2000", "--req", peticion,
        ],
        capture_output=True,
        text=True,
        timeout=5,
    )


def modelos_presentes():
    respuesta = servicio("scene/info", "gz.msgs.Empty", "gz.msgs.Scene")
    if respuesta.returncode != 0:
        return set()
    return set(re.findall(r'^model \{\n  name: "([^"]+)"', respuesta.stdout, re.MULTILINE))


def insertar():
    plazo = time.monotonic() + 20
    presentes = modelos_presentes()
    while "gen3" not in presentes and time.monotonic() < plazo:
        time.sleep(0.5)
        presentes = modelos_presentes()
    if "gen3" not in presentes:
        raise RuntimeError(
            "No se encuentra el robot gen3 en el mundo default. Comprueba que "
            "Gazebo esté arrancado con gen3_ft_sim y ejecuta el script desde "
            "el mismo contenedor."
        )

    antiguos = presentes.intersection(
        modelo for nombre, *_ in OBJETOS for modelo in (nombre, f"soporte_{nombre}")
    )
    if antiguos:
        raise RuntimeError(
            "La escena contiene bloques o soportes de una versión anterior. "
            "Vuelve a iniciar Gazebo con /alumno/practica4.launch.py para cargar la escena actual."
        )

    for modelo in modelos_sdf():
        nombre = modelo.attrib["name"]
        if nombre in presentes:
            print(f"{nombre} ya está en Gazebo.")
            continue

        sdf = ET.Element("sdf", version="1.9")
        sdf.append(modelo)
        peticion = f"sdf: {json.dumps(ET.tostring(sdf, encoding='unicode'))} allow_renaming: false"
        respuesta = servicio("create/blocking", "gz.msgs.EntityFactory", "gz.msgs.Boolean", peticion)
        if respuesta.returncode == 0 and respuesta.stdout.strip() == "data: true":
            print(f"{nombre} añadido a Gazebo.")
        elif nombre in modelos_presentes():
            print(f"{nombre} ya está en Gazebo.")
        else:
            detalle = respuesta.stderr.strip() or respuesta.stdout.strip() or "sin respuesta"
            raise RuntimeError(f"No se pudo añadir {nombre} a Gazebo ({detalle}).")


if __name__ == "__main__":
    try:
        insertar()
    except FileNotFoundError:
        sys.exit("No se encuentra gz. Ejecuta source /opt/ros/jazzy/setup.bash en el contenedor.")
    except subprocess.TimeoutExpired:
        sys.exit("Gazebo no respondió a tiempo. Comprueba que la simulación está en marcha.")
    except RuntimeError as error:
        sys.exit(str(error))
