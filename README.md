<div align="center">

# Rovert-O System

**Rover móvil semiautónomo con mapeo 2D SLAM por LiDAR, evasión reactiva de obstáculos y Estación Terrena inalámbrica vía ESP-NOW.**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy%20Jalisco-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Ubuntu 24.04](https://img.shields.io/badge/OS-Ubuntu%2024.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![PlatformIO ESP32](https://img.shields.io/badge/PlatformIO-ESP32%20WROOM-F5822A?logo=platformio&logoColor=white)](https://platformio.org/)
[![Python GUI](https://img.shields.io/badge/GUI-Python%203%20%7C%20CustomTkinter-3776AB?logo=python&logoColor=white)](ground_station_gui/GUI/main.py)
[![Gazebo Harmonic](https://img.shields.io/badge/Sim-Gazebo%20Harmonic-FF6B00)](https://gazebosim.org/)
[![ESP-NOW 2.4 GHz](https://img.shields.io/badge/Radio-ESP--NOW%202.4%20GHz-00979D)](docs/ICD.md)

[Descripción](#descripción-general) •
[Galería y Demo](#galería-y-demostración) •
[Arquitectura](#arquitectura-del-sistema) •
[Estructura](#estructura-del-repositorio) •
[Inicio Rápido](#inicio-rápido) •
[Guía de Entorno](#guía-de-configuración-github--vs-code--platformio) •
[Documentación](#documentación-técnica)

</div>

---

## Descripción General

**Rovert-O** integra percepción espacial en **ROS 2 Jazzy** sobre **Raspberry Pi 4B**, control embebido en **ESP32-WROOM** y telemetría/mando en tiempo real hacia una **Estación Terrena** en Python mediante radio **ESP-NOW**.

### Características Clave

- **Mapeo 2D SLAM y Odometría Láser:** reconstrucción de mapas con **LiDAR LD19** y `slam_toolbox` acoplado a odometría scan-to-scan (`laser_odom_node`).
- **Navegación Reactiva:** máquina de estados (`STANDBY`, `EXECUTING`, `AVOIDING`, `GOAL_REACHED`) con evasión frontal de obstáculos (`lidar_guard_node`) y failsafes automáticos por pérdida de UART (1 s), radio (2 s) o sensores.
- **Protocolo Binario Compacto (`docs/ICD.md`):** comunicación a `115200` baud con verificación XOR y mapas comprimidos con `zlib` en fragmentos de hasta `198 B` (`0x06 MAP`).
- **Estación Terrena en Tiempo Real:** interfaz en `CustomTkinter` (`ground_station_gui/GUI/main.py`) para enviar comandos de misión/avance, visualizar el mapa 2D, graficar telemetría en vivo y exportar sesiones a `.csv` o `.xlsx`.
- **Registro de Evidencias y Simulación:** grabación continua a bordo con `ros2 bag record` (`~/rover_logs/`), exportación automática de sesiones CSV en tierra, decodificador de mapas `.png`/`.pgm` (`gs_map_decoder.py`) y gemelo digital en **Gazebo Harmonic**.

---

## Galería y Demostración

<table>
  <tr>
    <td align="center" width="50%">
      <img src="pictures/WhatsApp%20Image%202026-12-03%20at%206.44.22%20PM.jpeg" alt="Prototipo físico Rovert-O" width="100%" />
      <br />
      <sub><b>Prototipo físico de Rovert-O:</b> chasis con aislamiento térmico MLI, LiDAR LD19 frontal invertido, antena monopolo de 2.4 GHz y panel solar lateral.</sub>
    </td>
    <td align="center" width="50%">
      <img src="pictures/WhatsApp%20Image%202026-12-03%20at%206.41.34%20PM.jpeg" alt="Estación Terrena recibiendo mapa SLAM y telemetría" width="100%" />
      <br />
      <sub><b>Estación Terrena (GUI):</b> recepción en vivo de mapa 2D SLAM, velocidad lineal, estado de misión y salud de la Raspberry Pi vía ESP-NOW.</sub>
    </td>
  </tr>
</table>

> [!TIP]
> **Video de demostración en funcionamiento:** [Ver / descargar demo física del rover (`WhatsApp Video 2026-12-03 at 6.43.17 PM.mp4`)](pictures/WhatsApp%20Video%202026-12-03%20at%206.43.17%20PM.mp4).

---

## Arquitectura del Sistema

```mermaid
flowchart LR
    LIDAR["LiDAR LD19 (230400 baud)"] --> PI["Raspberry Pi 4B (ROS 2 Jazzy)"]
    PI <-->|"UART1 115200 baud (0x66, 0x90, 0x06, 0x01)"| ESP_OB["ESP32 Onboard (Motores + MPU6050 + DS18B20)"]
    ESP_OB <-->|"ESP-NOW 2.4 GHz (Canal 1)"| ESP_GS["ESP32 Ground Station"]
    ESP_GS <-->|"USB Serial 115200 baud"| GUI["Estación Terrena GUI (Python)"]
```

### Protocolo Binario y Frecuencias (`docs/ICD.md`)

| ID | Trama | Dirección | Frecuencia | Tamaño | Contenido Principal |
| :---: | :--- | :--- | :---: | :---: | :--- |
| `0x01` | `COMMAND` | GS $\rightarrow$ Rover | Evento | `13 B` | `cmd_id` (`STOP`, `MOVE`, `START_MISSION`, `STOP_MISSION`), `distance_m`, `angle_deg` |
| `0x02` | `NAV` | Rover $\rightarrow$ GS | `10 Hz` | `36 B` | Orientación (`yaw`, `pitch`, `roll`), aceleración lineal (`ax`, `ay`, `az`) y velocidad |
| `0x03` | `POWER` | Rover $\rightarrow$ GS | `1 Hz` | `17 B` | Voltaje, corriente y banderas de potencia |
| `0x04` | `THERMAL` | Rover $\rightarrow$ GS | `0.1 Hz` | `21 B` | 3 canales de temperatura `DS18B20` y alertas térmicas |
| `0x05` | `HEALTH` | Rover $\rightarrow$ GS | `0.5 Hz` | `15 B` | Estado del rover, obstáculo, CPU/RAM/Temp de RPi y estado de sensores |
| `0x06` | `MAP` | Rover $\rightarrow$ GS | $\le 0.08\text{ Hz}$ | `8..205 B` | Fragmentos comprimidos con `zlib` del mapa de ocupación 2D |
| `0x66` | `DRIVE_STATE` | Pi $\rightarrow$ ESP32 | `5 Hz` + evento | `4 B` | Estado de evasión hacia drivers (`CLEAR`, `LEFT`, `RIGHT`, `STOP`, `HOLD`) |
| `0x90` | `PI_TELEMETRY` | Pi $\rightarrow$ ESP32 | `10 Hz` | `12 B` | Velocidad `/odom`, salud de RPi, banderas UART/LiDAR y `rover_status` |

### Pinout de Referencia en `ESP32-WROOM` (`esp32_onboard`)

| Subsistema | Pines en `ESP32-WROOM` | Notas |
| :--- | :--- | :--- |
| **Motores TB6612FNG** | `fl(13,14,27)`, `rl(26,25,33)`, `fr(32,16,17)`, `rr(18,19,21)`, `STBY=22` | `PWM, IN1, IN2` (ver [main.cpp](firmware/esp32_onboard/src/main.cpp)) |
| **UART1 $\leftrightarrow$ Raspberry Pi** | `RX = GPIO 34` $\leftarrow$ Pi `Pin 8`, `TX = GPIO 23` $\rightarrow$ Pi `Pin 10`, `GND` $\leftrightarrow$ `Pin 6` | Definidos en [Config.h](firmware/esp32_onboard/src/Config.h) |
| **IMU `MPU6050` (I2C)** | `SDA = GPIO 15`, `SCL = GPIO 5`, `3V3`, `GND` | Driver no bloqueante a `100 kHz` ([mpu6050_sensor.cpp](firmware/esp32_onboard/src/mpu6050_sensor.cpp)) |
| **Temperatura `DS18B20`** | `DATA = GPIO 4`, `3V3`, `GND` | Bus OneWire no bloqueante ([tempSensors.cpp](firmware/esp32_onboard/src/tempSensors.cpp)) |

---

## Estructura del Repositorio

```text
rovert-o-system/
├── firmware/
│   ├── esp32_onboard/          # Firmware PlatformIO del rover (motores, UART1, ESP-NOW, MPU6050, DS18B20)
│   └── esp32_ground_station/   # Firmware PlatformIO puente ESP-NOW <-> USB Serial en tierra
├── roverto_ws/src/             # Workspace ROS 2 Jazzy para Raspberry Pi 4 y simulación
│   ├── roverto_autonomy/       # laser_odom_node, lidar_guard_node, map_compressor_node, esp32_bridge_node
│   ├── roverto_bringup/        # Launchers reales y de simulación (real_rover.launch.xml)
│   ├── roverto_description/    # Modelo URDF/Xacro y calibración única (rover_calibration.yaml)
│   ├── roverto_gazebo/         # Mundos y plugins de Gazebo Harmonic
│   └── roverto_navigation/     # Configuración de slam_toolbox y vistas RViz2
├── ground_station_gui/         # Aplicación Python de Estación Terrena (GUI, gráficas, CSV/XLSX, decoder)
├── docs/                       # Especificación técnica, ICD, despliegue y guías por equipo
├── pictures/                   # Fotografías y video de pruebas físicas
└── README.md                   # Este documento
```

---

## Inicio Rápido

### A. Estación Terrena (GUI en Linux o Windows)

1. Instala las dependencias de Python (solo la primera vez):
   ```bash
   pip install -r ground_station_gui/requirements.txt
   ```
2. Conecta la `ESP32 Ground Station` por USB (asegurándote de cerrar cualquier Monitor Serial abierto) y ejecuta:
   ```bash
   cd ground_station_gui
   python3 GUI/main.py
   ```
   > En Linux usa `/dev/ttyUSB0` por defecto; en Windows o puertos distintos puedes indicar el puerto con `GS_PORT`:
   > ```powershell
   > $env:GS_PORT="COM3"; python GUI\main.py
   > ```

### B. Firmware ESP32 (`esp32_onboard` y `esp32_ground_station`)

1. Abre **directamente** la subcarpeta del microcontrolador en VS Code + PlatformIO (no la raíz del repo):
   - Rover: [`firmware/esp32_onboard`](firmware/esp32_onboard)
   - Estación Terrena: [`firmware/esp32_ground_station`](firmware/esp32_ground_station)
2. Verifica las direcciones MAC Wi-Fi STA en ambos `src/Config.h`:
   - `GROUND_STATION_MAC` en [`firmware/esp32_onboard/src/Config.h`](firmware/esp32_onboard/src/Config.h)
   - `ROVER_MAC` en [`firmware/esp32_ground_station/src/Config.h`](firmware/esp32_ground_station/src/Config.h)
3. Compila y sube el entorno `esp32dev` desde el botón **Upload (`→`)** de PlatformIO o por terminal:
   ```bash
   pio run -d firmware/esp32_onboard -e esp32dev -t upload
   pio run -d firmware/esp32_ground_station -e esp32dev -t upload
   ```

### C. Raspberry Pi 4 (ROS 2 Jazzy) y Simulación en Gazebo

- **Despliegue en el rover físico:** sigue la guía completa en [`docs/DEPLOYMENT.md`](docs/DEPLOYMENT.md) para configurar UART (`/dev/ttyAMA0`), driver `ldlidar_stl_ros2` y lanzar `ros2 launch roverto_bringup real_rover.launch.xml`.
- **Simulación sin hardware (Gazebo Harmonic):** consulta [`docs/SIMULATION.md`](docs/SIMULATION.md) para correr los mundos virtuales de prueba.

---

## Guía de Configuración (GitHub + VS Code + PlatformIO)

Si es tu primera vez trabajando con el repositorio en Windows o configurando PlatformIO desde cero, despliega cada sección:

<details>
<summary><b>1. Instalaciones iniciales (Git, VS Code y drivers USB CP2102 / CH340)</b></summary>

1. **Git para Windows:** descarga e instala desde [git-scm.com/download/win](https://git-scm.com/download/win) dejando las opciones predeterminadas.
2. **Visual Studio Code:** descarga e instala desde [code.visualstudio.com/Download](https://code.visualstudio.com/Download).
3. **Drivers USB del ESP32** (para que Windows detecte el puerto `COM`):
   - Chip **CP2102:** instala el [Driver Silicon Labs CP210x](https://www.silabs.com/developers/usb-to-uart-bridge-vcp-drivers) (*Universal Windows Driver*).
   - Chip **CH340 / CH341:** instala el [Driver WCH CH341SER](http://www.wch-ic.com/downloads/CH341SER_EXE.html).

</details>

<details>
<summary><b>2. Extensiones recomendadas en VS Code</b></summary>

Abre **VS Code**, ve a **Extensiones** (`Ctrl + Shift + X`) e instala:
- **PlatformIO IDE** (compilación y carga de firmware en ESP32; al finalizar la instalación reinicia VS Code).
- **C/C++** (Microsoft).
- **CMake Tools** (soporte para paquetes CMake de ROS 2).

</details>

<details>
<summary><b>3. Clonar el repositorio desde VS Code o terminal</b></summary>

- **Desde VS Code:** presiona `Ctrl + Shift + P`, escribe `Git: Clone`, pega:
  ```text
  https://github.com/gomezluis2907/rovert-o-system.git
  ```
  elige una carpeta destino, inicia sesión en GitHub si lo solicita y haz clic en **Open**.
- **Desde terminal:**
  ```bash
  git clone https://github.com/gomezluis2907/rovert-o-system.git
  ```

</details>

<details>
<summary><b>4. Regla de PlatformIO para compilar y subir al ESP32</b></summary>

> [!IMPORTANT]
> PlatformIO solo reconoce el proyecto si abres directamente la subcarpeta que contiene `platformio.ini` (`firmware/esp32_onboard` o `firmware/esp32_ground_station`), no la carpeta raíz `rovert-o-system`.

1. **File $\rightarrow$ Open Folder...** y selecciona `rovert-o-system/firmware/esp32_onboard` (o `esp32_ground_station`).
2. Conecta tu ESP32 con un cable USB de datos.
3. En la barra inferior de VS Code usa:
   - **Palomita ($\checkmark$):** compilar para verificar errores.
   - **Flecha ($\rightarrow$):** compilar y subir firmware al ESP32 (`[SUCCESS]` al terminar).
   - **Enchufe:** abrir Monitor Serial a `115200` baud.

</details>

<details>
<summary><b>5. Solución de problemas comunes (Windows y Linux)</b></summary>

- **`Connecting........_____.....` y se detiene:** mantén presionado el botón físico **BOOT** de la ESP32 apenas aparezcan los puntos hasta que comience a mostrar `Writing at 0x...`, luego suéltalo.
- **`Could not open port COM...` / `/dev/ttyUSB0` ocupado:** cierra cualquier Monitor Serial o ventana de `GUI/main.py` que tenga abierto el puerto, y verifica el driver USB (`CP2102`/`CH340`) o permisos `dialout` en Linux (`sudo usermod -aG dialout $USER`).
- **`Brownout detector was triggered` al arrancar Wi-Fi:** el cable USB o fuente tiene caída de voltaje bajo carga; cambia a un cable USB corto de buena calidad o alimenta con fuente estable de 5 V.

</details>

<details>
<summary><b>6. Flujo de trabajo en GitHub (Pull, Commit y Push)</b></summary>

- **Desde VS Code (`Ctrl + Shift + G`):**
  1. Antes de editar, abre el menú `...` $\rightarrow$ **Pull** para descargar cambios recientes.
  2. Tras probar tus cambios, haz clic en **`+`** (*Stage All Changes*) sobre *Changes*.
  3. Escribe un mensaje descriptivo (ej. `feat: ajustar calibración de motores`), haz clic en **Commit** y luego en **Sync Changes** (**Push**).
- **Desde terminal:**
  ```bash
  git pull
  git status -s
  git add <archivos>
  git commit -m "feat: descripcion breve del cambio"
  git push
  ```

</details>

---

## Documentación Técnica

| Documento | Descripción |
| :--- | :--- |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Especificación maestra del sistema, árbol TF y diseño ligero |
| [docs/ICD.md](docs/ICD.md) | Contrato binario exacto de tramas (`0x01`..`0x06`, `0x55`, `0x66`, `0x90`) y checksum XOR |
| [docs/STATE_MACHINE.md](docs/STATE_MACHINE.md) | Transiciones de la máquina de estados y reglas de evasión/seguridad |
| [docs/BRIDGE.md](docs/BRIDGE.md) | Diseño del puente UART + ESP-NOW entre Raspberry Pi y ESP32 |
| [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md) | Guía de instalación y arranque en la Raspberry Pi 4 física |
| [docs/GS.md](docs/GS.md) | Rutina operativa de la Estación Terrena y visualización |
| [docs/TELECOM.md](docs/TELECOM.md) | Flujo de compilación y carga para el equipo de Telecomunicaciones |
| [docs/SIMULATION.md](docs/SIMULATION.md) | Guía para correr simulaciones en Gazebo Harmonic |
| [docs/ROS2_DEVELOPMENT.md](docs/ROS2_DEVELOPMENT.md) | Referencia de desarrollo, nodos y tópicos en ROS 2 Jazzy |

---

## Pruebas Automatizadas

- **Estación Terrena (`ground_station_gui`):**
  ```bash
  python3 -m pytest ground_station_gui/tests
  ```
- **Paquetes ROS 2 (`roverto_ws`):**
  ```bash
  python3 -m pytest roverto_ws/src/roverto_autonomy/test
  ```
