# Práctica 4 · Teleoperación del Kinova Gen3

Ejecuta cada bloque en una terminal del contenedor `kinova-phantom_container`.
El proyecto del ordenador está montado en `/alumno`. Abre una terminal desde el
ordenador con este comando.

```bash
sudo docker exec -it kinova-phantom_container bash
```

## Simulación

Si ya tienes Gazebo abierto, cierra su lanzamiento con Ctrl+C antes de
aplicar la nueva escena y la postura inicial. Usa una sola simulación Gen3
por dominio ROS y partición de Gazebo.

```bash
cd /teleoperacion
source /opt/ros/jazzy/setup.bash
source kinova/install/setup.bash
source control/install/setup.bash
ros2 launch /alumno/practica4.launch.py headless:=false
```

El lanzamiento coloca los tres cubos manipulables en el suelo y arranca el
brazo con el codo flexionado y la pinza orientada hacia abajo. Mantén Gazebo
en reproducción durante la teleoperación.

## Probar Gazebo con el teclado

Con Gazebo en marcha, abre otra terminal del contenedor y ejecuta la interfaz
en modo teclado. Puedes hacerlo con el puente del PHANTOM apagado. Si ya hay
otra instancia de la interfaz abierta, ciérrala primero con **Esc**.

```bash
source /opt/ros/jazzy/setup.bash
cd /alumno
python3 control_phantom.py --ros-args -p input_mode:=keyboard
```

Mantén **Espacio** pulsado con la ventana de la interfaz enfocada para mover
el brazo. Cada par de teclas manda en el sentido negativo o positivo del
eje correspondiente en la base del Kinova.

| Eje | Traslación − / + | Rotación − / + |
| --- | --- | --- |
| X | **A / D** | **J / L** |
| Y | **S / W** | **K / I** |
| Z | **Q / E** | **U / M** |

Suelta **Espacio** para parar de inmediato. Si la ventana pierde el foco o
deja de recibir datos del Kinova, pulsa **Espacio** de nuevo cuando se
recupere. **O** y **P** seleccionan solo rotación o solo traslación. Pulsa de
nuevo la tecla del modo activo para volver al modo normal.

Usa **F** para abrir la pinza, **G** para cerrarla y **Esc** para salir. La
pinza se puede accionar con **Espacio** suelto. La interfaz muestra la fuerza
de muñeca durante la prueba y la salida háptica queda desactivada.

## PHANTOM Omni

Con el dispositivo conectado y configurado en Touch Setup, abre otra terminal
del contenedor y ejecuta el puente de ROS 2.

```bash
cd /teleoperacion
source /opt/ros/jazzy/setup.bash
source phantom/install/setup.bash
ros2 run sensable_phantom sensable_phantom
```

## Interfaz

```bash
source /opt/ros/jazzy/setup.bash
cd /alumno
python3 control_phantom.py
```

- Mantén pulsado el botón frontal del PHANTOM y desplaza o gira el lápiz.
  El desplazamiento respecto al punto de pulsación ordena velocidad lineal.
  El giro relativo fija la orientación objetivo. Suelta el botón para parar.
  Izquierda y derecha del lápiz (X del PHANTOM) mueven X del Kinova. Arriba
  y abajo (Y del PHANTOM) mueven Z. Adelante y atrás (Z del PHANTOM) mueven Y.
  La fuerza usa la correspondencia inversa. El giro de la muñeca mantiene
  su propio control de orientación.
- Pulsa **O** en la ventana para activar **solo orientación**. Con el botón
  frontal pulsado, la muñeca sigue la orientación actual de la punta del lápiz
  y el mando lineal se mantiene a cero.
- Pulsa **P** para activar **solo posición** y desplazar el brazo con el lápiz.
  El mando angular se mantiene a cero. Pulsa de nuevo la tecla del modo
  activo para volver al modo normal. Al alternar se descartan las órdenes de
  movimiento pendientes y se toma una nueva referencia si el frontal sigue pulsado.
- Mantén pulsado el **botón trasero** del PHANTOM para abrir la pinza.
  Al soltarlo, la pinza se cierra. Puedes usarlo con el botón frontal suelto.
  Tras arrancar la interfaz, el primer cierre requiere pulsar y soltar el botón.
- También puedes mantener **F** para abrir o **G** para cerrar desde la ventana.
  El botón trasero tiene prioridad mientras está pulsado. El botón y el
  teclado limitan la consigna de pinza a 0,05 al abrir y 0,95 al cerrar.
- Pulsa **T** con el botón frontal suelto, el brazo quieto y la pinza libre de
  contacto para tarar el sensor en esa orientación. Si cambia la orientación,
  también puede cambiar la componente del peso medida en la muñeca.
- El punto blanco y **centro de agarre XYZ** indican el centro entre las dos
  mordazas. Las vistas muestran las posiciones iniciales de los cubos. Sigue
  su movimiento en Gazebo.
- Para recoger un cubo, desactiva el modo **solo orientación** y tara la
  fuerza antes del contacto. Abre la pinza con el botón trasero y sitúa las
  mordazas sobre el cubo. Baja despacio hasta rodearlo, suelta el botón trasero
  para cerrar la pinza y eleva el brazo. Para soltar el cubo, vuelve a pulsar
  el botón trasero.
- Mantén el botón frontal pulsado para sentir la fuerza durante el agarre
  y la elevación. Para abrir o cerrar en el sitio, mantén el lápiz centrado
  en la posición de referencia del botón frontal.

## Comprobar el eje Z

1. Activa **solo posición** con **P**. Si el lápiz está
   cerca del límite de su recorrido, suelta el frontal, recentra el lápiz y
   vuelve a pulsarlo.
2. Mantén pulsado el frontal y sube o baja el lápiz más de 5 mm desde la
   referencia. Verás variar Y en **PHANTOM XYZ**. Compara Z de **velocidad lineal enviada XYZ**
   con la altura en **centro de agarre XYZ**.

Si el mando vertical resulta demasiado lento, puedes duplicar su ganancia
desde el arranque de la interfaz. El límite lineal sigue siendo 0,05 m/s y
la ganancia no modifica la fuerza háptica.

```bash
python3 control_phantom.py --ros-args -p vertical_gain:=2.0
```

## Simular retardo de comunicación

Con Gazebo y el puente PHANTOM en marcha, ejecuta un comando cada vez desde
`/alumno`. Cierra la interfaz con **Esc** entre pruebas.

```bash
# Referencia sin retardo artificial
python3 control_phantom.py --ros-args -p delay_aware:=false

# 400 ms de ida, solo en las órdenes de movimiento del brazo
python3 control_phantom.py --ros-args -p command_delay_ms:=400.0 -p delay_aware:=false

# 400 ms de vuelta, solo en la fuerza que recibe el PHANTOM
python3 control_phantom.py --ros-args -p feedback_delay_ms:=400.0 -p delay_aware:=false
```

- **Ida.** Con el botón frontal pulsado, desplaza el lápiz y vuelve al centro
  sin soltar el botón. Compara cuándo cambia la **velocidad lineal enviada**.
- **Vuelta.** Tara la fuerza antes del contacto. Con el botón frontal
  pulsado, compara cuándo aparece el cambio en **fuerza medida en muñeca**
  y cuándo llega a **fuerza enviada al PHANTOM**.

Los retardos se ajustan por separado entre 0 y 2000 ms. Para combinarlos,
incluye ambos parámetros `-p` en la misma ejecución. Los valores activos
aparecen en la interfaz. Usa `delay_aware:=true` para activar el ajuste de
ganancia y filtrado con los mismos retardos. Al soltar el botón frontal se
vacían las colas y se envían velocidad y fuerza cero de inmediato.

## Vídeo demostrativo

[![Ver demostración en YouTube](https://img.youtube.com/vi/nxLufvNeUSI/hqdefault.jpg)](https://youtu.be/nxLufvNeUSI)

[Ver vídeo demostrativo de la teleoperación con PHANTOM Omni](https://youtu.be/nxLufvNeUSI).
