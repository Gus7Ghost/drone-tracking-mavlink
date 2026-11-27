# Seguimiento visual autónomo para drones (MAVLink y YOLOv8)

[![Python](https://img.shields.io/badge/Python-3.9%2B-blue.svg)](https://www.python.org/)
[![MAVLink](https://img.shields.io/badge/MAVLink-v2.0-blueviolet.svg)](https://mavlink.io/)
[![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-red.svg)](https://ardupilot.org/)
[![YOLOv8](https://img.shields.io/badge/YOLO-v8-yellowgreen.svg)](https://ultralytics.com/)

Autor: Gustavo Bryan López Cosme (FIIS UNI | LabIAR)

Prototipo en Python que conecta la detección de objetos con YOLOv8 a un lazo de control PID para guiar un dron en simulador ArduPilot SITL (vía MAVProxy) mediante mensajes MAVLink v2.0.

```mermaid
flowchart LR
    A[Cámara a bordo] --> B[Inferencia YOLOv8]
    B --> C[Error respecto al centro del cuadro]
    C --> D[Controlador PID]
    D --> E[Mensaje MAVLink SET_POSITION_TARGET]
    E --> F[ArduPilot SITL / Dron]
```

## Funcionamiento del lazo de control

El script `uav_tracker.py` detecta el objetivo (persona o vehículo) en tiempo real y calcula el desplazamiento del bounding box respecto al centro de la imagen. Con ese error ajusta tres ejes por separado:

* **Yaw / desplazamiento lateral (Vy):** corrige la desviación horizontal para centrar al objetivo en cámara.
* **Altitud (Vz):** compensa la posición vertical respecto al blanco.
* **Avance (Vx):** regula la distancia estimada usando el tamaño relativo del bounding box.

Las velocidades calculadas se envían al autopiloto usando el mensaje `SET_POSITION_TARGET_LOCAL_NED` de MAVLink v2.0 en marco NED.

## Desempeño en simulación

* Latencia total por ciclo (inferencia + PID + envío MAVLink): por debajo de 38 ms
* Frecuencia de envío de comandos: 25 Hz constantes hacia SITL
* Comportamiento: mantiene el seguimiento del blanco en pruebas SITL ante giros bruscos y perturbaciones de viento simuladas

## Ejecución local

Requiere tener ArduPilot SITL o MAVProxy escuchando en `localhost:14550`:

```bash
git clone https://github.com/Gus7Ghost/drone-tracking-mavlink.git
cd drone-tracking-mavlink
pip install -r requirements.txt
python uav_tracker.py
```
