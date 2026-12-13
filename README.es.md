# Celda robótica de clasificación

[![CI](https://github.com/MDLTE/robotic-sorting-cell/actions/workflows/ci.yml/badge.svg)](https://github.com/MDLTE/robotic-sorting-cell/actions/workflows/ci.yml)

*[Read in English](README.md)*

Un UR5e simulado que encuentra objetos con una cámara de profundidad cenital, los recoge con una ventosa y deja cada uno en la caja de su color. Si un agarre falla, vuelve a mirar y lo intenta otra vez.

![El robot acomoda seis objetos en cuatro cajas](docs/media/sorting.gif)

*Corrida completa con seis objetos, a velocidad 3x.*

**Tecnologías:** ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, PCL, BehaviorTree.CPP y Docker. La percepción, la tarea y la ventosa están escritas en C++.

## Resultados

Cada escena tiene 8 cubos y cilindros con colores, posiciones y orientaciones al azar. Un script revisa en el simulador en qué caja terminó cada objeto, así que el resultado no depende de lo que reporta el robot.

| Prueba | Escenas | En la caja correcta | Agarres fallidos | Tiempo medio por objeto |
|---|---|---|---|---|
| Normal | 50 | 400 / 400 | 0 | 7.1 s |
| Con 30 % de los agarres fallando a propósito | 10 | 80 / 80 | 25 | 9.3 s |

La percepción se midió aparte, en 80 escenas con 760 objetos. Los encontró todos con el color y la forma correctos, y el error de posición fue de 0.3 mm en promedio y 1.2 mm como máximo.

Estos números son de simulación. La cámara no tiene ruido y los objetos son simples, así que una celda real tendría peores resultados. Los datos de cada escena están en [docs/results](docs/results).

## Cómo funciona

```mermaid
flowchart LR
    camera[Cámara RGB-D] -->|nube de puntos| perception[Nodo de percepción]
    perception -->|pose, color y forma| task[Nodo de tarea<br>behavior tree]
    task -->|metas de movimiento| moveit[MoveIt 2]
    moveit -->|trayectorias| robot[UR5e en Gazebo]
    task -->|encender / apagar| suction[Plugin de la ventosa]
    suction -->|si sostiene algo o no| task
```

### Percepción

![Objetos detectados con su color y forma, sobre la nube de puntos](docs/media/perception.png)

El nodo de percepción recorta la nube de puntos a la zona de trabajo, quita la mesa con RANSAC y agrupa los puntos restantes en objetos. Mide cada objeto en su cara superior: el tono da el color, y qué tanto llena su rectángulo envolvente distingue un cubo de un cilindro.

### Tarea

Un [behavior tree](src/sorting_cell_task/trees/sort_objects.xml) decide qué hacer a continuación. El robot recuerda los objetos que vio y va directo de uno al siguiente. Solo vuelve a mirar la mesa después de un agarre fallido o cuando ya no le quedan objetos. Tras tres intentos fallidos, deja ese objeto y sigue con los demás.

![Un agarre fallido seguido de uno exitoso](docs/media/retry.gif)

*El primer agarre falla a propósito. El robot sube vacío, vuelve a mirar y recoge el objeto al segundo intento. Velocidad 1.5x.*

### Ventosa

Gazebo no incluye una ventosa, y su unión separable necesita saber de antemano qué objeto va a sujetar. [Este plugin](src/sorting_cell_gazebo/src/suction_gripper.cpp) sujeta un objeto solo cuando la ventosa sella contra una cara plana. También puede hacer fallar una parte de los agarres, para probar los reintentos.

## Cómo correrlo

Necesitas Linux con X11, una GPU NVIDIA, [Docker](https://docs.docker.com/engine/install/) con Compose y el [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html). Se desarrolló en Ubuntu 22.04 con una RTX 4060 Laptop.

1. Construye la imagen e inicia el contenedor. La primera vez descarga varios GB.

   ```bash
   git clone https://github.com/MDLTE/robotic-sorting-cell.git
   cd robotic-sorting-cell
   docker compose -f docker/compose.yaml up -d --build
   ```

   Si `id -u` no muestra 1000, primero crea `docker/.env` con tu `UID=` y `GID=`, para que el contenedor pueda escribir en el repositorio.

2. Abre una terminal en el contenedor y compila el workspace.

   ```bash
   docker compose -f docker/compose.yaml exec dev bash
   colcon build
   source install/setup.bash
   ```

3. Inicia la simulación. Se abren Gazebo y RViz.

   ```bash
   ros2 launch sorting_cell_bringup sim.launch.py
   ```

4. En otra terminal del contenedor, agrega objetos y clasifícalos.

   ```bash
   python3 tools/spawn_objects.py --count 6
   ros2 launch sorting_cell_bringup sort.launch.py
   ```

Para ver los reintentos, inicia la simulación con `suction_failure_rate:=0.3`. Agrega `gui:=false rviz:=false` para correrla sin ventanas.

Para repetir las mediciones, con la simulación corriendo:

```bash
python3 tools/evaluate_sorting.py --scenes 50 --seed 1000 --output results.csv
python3 tools/evaluate_perception.py --scenes 20
```

## Decisiones de diseño

- **Los objetos se separan vistos desde arriba.** Agrupar los puntos en 3D a veces partía un cubo en dos, porque la cámara alcanza a ver una franja de su costado. Ignorar la altura lo resolvió, y una prueba unitaria cubre el caso.
- **Líneas rectas cerca de los objetos.** El robot baja y sube la ventosa con movimientos lineales, y se traslada con movimientos punto a punto, que son repetibles. Si el movimiento directo no es posible, usa un planificador por muestreo.
- **El codo siempre va arriba.** Varias posturas del brazo llegan al mismo punto, y con el codo abajo podía golpear la mesa. El nodo de tarea calcula la postura con el codo arriba antes de pedirle el movimiento a MoveIt.
- **El CI parte de una imagen de ROS sin nada extra.** Instala solo lo que declaran los paquetes, así que si falta una dependencia falla ahí y no en la computadora de alguien más.

## Límites

- Solo maneja cubos y cilindros separados, de unos 4 cm y en cuatro colores. No admite objetos que se toquen entre sí.
- La ventosa es un modelo simple. No simula la presión de vacío ni cuánto peso soporta.
- Nunca se ha corrido en un robot real. Para eso haría falta calibrar la cámara y tolerar el ruido.

## Paquetes

| Paquete | Contenido |
|---|---|
| `sorting_cell_description` | Modelo del robot, mesa, cajas y cámara, y el mundo de Gazebo |
| `sorting_cell_gazebo` | Plugin de la ventosa |
| `sorting_cell_perception` | Detección de objetos y sus pruebas unitarias |
| `sorting_cell_task` | Behavior tree y movimientos del robot |
| `sorting_cell_interfaces` | Mensajes de los objetos detectados |
| `sorting_cell_moveit_config` | Configuración de MoveIt |
| `sorting_cell_bringup` | Launch files y vista de RViz |

Los scripts de [tools](tools) agregan objetos, miden los resultados y graban los videos.

## Autor

Marcelo De La Torre, Ingeniero en Robótica y Sistemas Digitales · [marcelo.dlte@gmail.com](mailto:marcelo.dlte@gmail.com)

Desarrollado con asistencia de Claude. Publicado bajo la [licencia MIT](LICENSE).
