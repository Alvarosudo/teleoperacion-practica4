"""Geometría compartida por Gazebo y la interfaz del operador."""

from xml.etree import ElementTree as ET

MASA_CUBO = 0.14

# Nombre, centro XY (m), lado (m), color RGB.
OBJETOS = (
    ("azul", 0.28, 0.12, 0.07, (69, 150, 224)),
    ("naranja", 0.39, 0.27, 0.07, (233, 150, 69)),
    ("verde", 0.50, -0.24, 0.07, (79, 181, 139)),
)


def cadena_pose(posicion):
    return " ".join(map(str, (*posicion, 0, 0, 0)))


def anadir_caja(link, nombre, posicion, dimensiones, color, friccion):
    for tipo in ("collision", "visual"):
        elemento = ET.SubElement(link, tipo, name=f"{nombre}_{tipo}")
        ET.SubElement(elemento, "pose").text = cadena_pose(posicion)
        caja = ET.SubElement(ET.SubElement(elemento, "geometry"), "box")
        ET.SubElement(caja, "size").text = " ".join(map(str, dimensiones))
        if tipo == "collision":
            superficie = ET.SubElement(elemento, "surface")
            ode = ET.SubElement(ET.SubElement(superficie, "friction"), "ode")
            ET.SubElement(ode, "mu").text = str(friccion)
            ET.SubElement(ode, "mu2").text = str(friccion)
        else:
            material = ET.SubElement(elemento, "material")
            ET.SubElement(material, "diffuse").text = " ".join(
                [str(canal / 255) for canal in color] + ["1"]
            )


def modelos_sdf():
    """Genera cubos manipulables con la cara inferior a nivel del suelo."""
    for nombre, x, y, lado, color in OBJETOS:
        cubo = ET.Element("model", name=f"cubo_{nombre}")
        ET.SubElement(cubo, "static").text = "false"
        ET.SubElement(cubo, "pose").text = cadena_pose((x, y, lado / 2))
        link = ET.SubElement(cubo, "link", name="cuerpo")
        inercial = ET.SubElement(link, "inertial")
        ET.SubElement(inercial, "mass").text = str(MASA_CUBO)
        inercia = ET.SubElement(inercial, "inertia")
        for eje in ("ixx", "iyy", "izz"):
            ET.SubElement(inercia, eje).text = str(MASA_CUBO * lado ** 2 / 6)
        anadir_caja(link, "cubo", (0, 0, 0), (lado, lado, lado), color, 1.3)
        yield cubo
