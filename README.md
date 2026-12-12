<div align="center">

# 🛰️ INTERESTELAR

### Seguidor de satélites en tiempo real con **ROS 2**, **Gazebo** y un **gemelo digital**

*Apunta una antena al cielo: la API N2YO calcula, ROS 2 coordina, un PIC16F18446 mueve y Gazebo lo refleja.*

![ROS2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113?style=for-the-badge)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Qt](https://img.shields.io/badge/Qt-PySide6-41CD52?style=for-the-badge&logo=qt&logoColor=white)
![MCU](https://img.shields.io/badge/MCU-PIC16F18446-CC0000?style=for-the-badge)
![API](https://img.shields.io/badge/API-N2YO-0A66C2?style=for-the-badge)

</div>

---

## 📖 ¿Qué es Interestelar?

**Interestelar** es un sistema de seguimiento de satélites (por defecto la ISS) que une software y hardware en un solo flujo:

1. 🌐 Consulta la posición del satélite en vivo a la **API de N2YO** y obtiene **azimut y elevación** (*look angles*) para la ubicación del observador (Bogotá, edificio de Ingeniería).
2. 🧠 Un **nodo central** decide qué apuntar según el modo de operación: `auto`, `manual` o `stop`.
3. 🔌 Un **puente UART** envía el objetivo a un microcontrolador **PIC16F18446** que mueve la antena real (azimut con PID + elevación).
4. 🪞 Al mismo tiempo, un **gemelo digital** en **Gazebo + ros2_control** replica el movimiento, y también se puede visualizar en **RViz2**.
5. 🖥️ Una **interfaz Qt (PySide6 + pyqtgraph)** permite controlar el modo, sintonizar el PID, cambiar de satélite por su ID NORAD y ver telemetría en gráficas.

> 💡 Se puede correr **solo simulación** (sin hardware) con `hw:=false`.

---

## 🧩 Arquitectura (diagrama de bloques)

```text
┌────────────┐   HTTPS (10 s)     ┌────────────────┐
│  API N2YO  │ ──────────────────►│  n2yo_connect  │
│(satélites) │                    │ cliente + CSV  │
└────────────┘                    └───────┬────────┘
                                          │ /satelite · /satelite/look_angles · /satelite/info
                                          ▼ (retorno: /satelite/norad_id)
                              ┌───────────────────────┐
┌──────────────┐              │                       │ /hw/goto · /hw/cmd┌───────────────────┐
│ satelite_gui │─/gui/*──────►│      central_node     │──────────────────►│    uart_bridge    │
│ interfaz_QT  │              │  auto · manual · stop │                   │  serial 9600 8N1  │
│  (PySide6)   │◄─/central/*──│ PID · límites · NORAD │◄──────────────────│    ASCII · PIC    │
└──────────────┘              │                       │ /hw/rx (respuesta)└───────────────────┘
                              └───────────────────────┘                             │
                                          │ /posicion_controller/commands (rad)     │
                                          ▼ (retorno: /joint_states)                │
                              ┌───────────────────────┐                             ▼
                              │      ros2_control     │                   ┌───────────────────┐
                              └───────────────────────┘                   │    PIC16F18446    │
                                          │                               │   PID · encoder   │
                                          ▼                               │ G · P I D · S Z X │
                              ┌───────────────────────┐                   └───────────────────┘
                              │       Gazebo Sim      │                             ▼
                              │    (gemelo digital)   │                   ┌───────────────────┐
                              └───────────────────────┘                   │    Antena real    │
                                          │                               │ azimut + elevación│
                                          ▼                               └───────────────────┘
                              ┌───────────────────────┐
                              │ robot_state_publisher │
                              │     + RViz2 (/tf)     │
                              └───────────────────────┘
```

### 🔄 Flujo en una frase

> **N2YO** → `n2yo_connect` → **`central_node`** → (`uart_bridge` → **PIC** → antena) **y** (`ros2_control` → **Gazebo**), mientras la **GUI Qt** supervisa y comanda todo a través del nodo central.

---

## 📁 Estructura del repositorio

```text
Interestelar-Proyect-/
├── config.bash                    # Variables de entorno (API key, Gazebo, PYTHONPATH del venv)
├── interestelar_pkg/              # 📦 Paquete ROS 2 principal (ament_python)
│   ├── launch/
│   │   ├── gz_launch.launch.py    # ⭐ Launch PRINCIPAL (Gazebo + todo el sistema)
│   │   ├── display.launch.py      # Visualización del modelo
│   │   └── rviz_satelite.launch.py# Visualización en RViz2
│   ├── interestelar_pkg/
│   │   ├── central.py             # 🧠 Nodo central (coordinador)
│   │   ├── n2yo_connect.py        # 📡 Cliente de la API N2YO
│   │   ├── uart_bridge.py         # 🔌 Puente serial ROS 2 ↔ PIC
│   │   └── joints_pub.py          # Publicador de joints (look angles → JointState)
│   ├── URDF/                      # Modelo del robot (xacro) + meshes STL
│   ├── worlds/world.sdf           # Mundo de Gazebo
│   ├── config/                    # controllers.yaml · bridge_config.yaml
│   ├── rviz2/rviz.rviz            # Configuración de RViz2
│   └── pos_satelite/              # Historial CSV de posiciones del satélite
└── interfaz_QT/                   # 📦 Paquete ROS 2 de la GUI
    └── interfaz_QT/
        ├── app.py                 # Ventana principal (ejecutable: satelite_gui)
        ├── protocol.py            # Validación del protocolo del PIC
        ├── telemetry.py           # Almacén y series de telemetría
        └── satelite_svg.py        # Gráfico SVG del satélite
```

---

## 🧠 Nodos y componentes

| Nodo / ejecutable | Paquete | Rol |
|---|---|---|
| `central_node` | `interestelar_pkg` | Cerebro del sistema. Recibe datos de la API, la GUI y el hardware; decide el objetivo según el modo y lo envía al PIC y/o a Gazebo. Publica el estado (`deseado`, `real`, `error`). |
| `n2yo_connect` | `interestelar_pkg` | Consulta N2YO, publica la posición (`/satelite`), los ángulos de apuntamiento (`/satelite/look_angles`) y la info del satélite. Puede guardar el historial en CSV. |
| `uart_bridge` | `interestelar_pkg` | Traduce `/hw/goto` y `/hw/cmd` a comandos ASCII para el PIC y publica lo que responde en `/hw/rx`. Incluye reconexión y reenvío periódico del comando vigente. |
| `joints_pub` | `interestelar_pkg` | Convierte *look angles* en `JointState` (útil para RViz). |
| `satelite_gui` | `interfaz_QT` | Interfaz Qt: modos, PID, NORAD, comandos crudos, telemetría y gráficas. |

### 🎛️ Modos de operación

| Modo | Comportamiento |
|---|---|
| `auto` | Sigue al satélite usando los *look angles* de la API. |
| `manual` | Apunta al azimut/elevación indicados desde la GUI. |
| `stop` | Detiene el envío de objetivos. |

### 📟 Protocolo del PIC (línea ASCII, máx. 23 caracteres)

| Comando | Significado |
|---|---|
| `A<grados>` / `E<grados>` | Azimut / Elevación |
| `G<az>,<el>` | Azimut y elevación simultáneos |
| `P<val>` `I<val>` `D<val>` | Ganancias PID |
| `S` | Parar |
| `Z` / `X` | Cero de azimut / de elevación |

El PIC responde con telemetría tipo `AZ=<valor>,EL=<valor>`.

---

## ✅ Requisitos

- 🐧 **Ubuntu 24.04** + **ROS 2 Jazzy** (el repositorio asume **Python 3.12**)
- 🌌 **Gazebo Sim** con los paquetes `ros_gz_sim` y `ros_gz_bridge`
- 🔑 Una **API key gratuita de [N2YO](https://www.n2yo.com/api/)**
- 🔌 *(Opcional)* PIC16F18446 conectado por USB-serial (`/dev/ttyUSB0`, 9600 baudios)

Instala las dependencias de ROS 2:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 \
  python3-venv python3-colcon-common-extensions
```

---

## 🚀 Instalación paso a paso

> 📌 `config.bash` y `n2yo_connect.py` asumen que el workspace está en **`~/Projects/Interestelar`** y que el entorno virtual está en **`~/Projects/Interestelar/venv`**. Respeta esas rutas (o ajústalas en ambos archivos).

### 1️⃣ Crear el workspace y clonar el repo

```bash
mkdir -p ~/Projects/Interestelar
cd ~/Projects/Interestelar
git clone https://github.com/DanielRobayo12/Interestelar-Proyect-.git src
```

### 2️⃣ Crear y activar el entorno virtual de Python 🐍

```bash
cd ~/Projects/Interestelar
python3 -m venv venv
source venv/bin/activate
pip install --upgrade pip
pip install PySide6 pyqtgraph numpy pyserial requests
```

> `config.bash` agrega el `site-packages` de este venv al `PYTHONPATH`, porque `ros2 run` y `ros2 launch` usan `/usr/bin/python3` e ignoran el venv. Por eso PySide6, pyqtgraph y numpy deben instalarse aquí.

### 3️⃣ Compilar el workspace

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Projects/Interestelar
colcon build --symlink-install
source install/setup.bash
```

### 4️⃣ Configurar tu API key de N2YO 🔑

Edita `config.bash` y reemplaza el valor de `N2YO_API_KEY` por **tu propia clave**:

```bash
export N2YO_API_KEY="TU_API_KEY_AQUI"
```

### 5️⃣ Cargar la configuración (`config.bash`) ⚙️

```bash
source ~/Projects/Interestelar/src/config.bash
```

Este script:
- exporta `N2YO_API_KEY`
- añade el paquete a `GZ_SIM_RESOURCE_PATH` para que Gazebo encuentre los *meshes*
- expone al `PYTHONPATH` las librerías del venv

> ⚠️ Ejecútalo **después** de `source install/setup.bash`, porque usa `ros2 pkg prefix interestelar_pkg`.

### 6️⃣ Lanzar el sistema completo 🛰️

```bash
ros2 launch interestelar_pkg gz_launch.launch.py
```

Esto abre Gazebo, el gemelo digital, `central_node`, `n2yo_connect`, `uart_bridge` y la **GUI Qt**.

---

## ⚡ Resumen rápido (copiar y pegar)

```bash
# Cada terminal nueva:
cd ~/Projects/Interestelar
source venv/bin/activate                 # 1) venv de Python
source /opt/ros/jazzy/setup.bash         # 2) ROS 2
source install/setup.bash                # 3) workspace
source src/config.bash                   # 4) config.bash
ros2 launch interestelar_pkg gz_launch.launch.py   # 5) ¡Despegue! 🚀
```

---

## 🎚️ Argumentos del launch

`gz_launch.launch.py` acepta argumentos con la sintaxis `nombre:=valor`:

| Argumento | Por defecto | Descripción |
|---|---|---|
| `world_name` | `world.sdf` | Mundo a cargar (carpeta `worlds/`) |
| `hw` | `true` | Lanza `uart_bridge` (puerto serie con el PIC) |
| `port` | `/dev/ttyUSB0` | Puerto serie del PIC16F18446 |
| `baud` | `9600` | Baudrate de la comunicación serial |
| `gui` | `true` | Interfaz Qt |
| `lanzar_central` | `True` | Lanza `central_node` en modo simulación |
| `ros_bridge` | `True` | Puente de `/clock` Gazebo ↔ ROS 2 |
| `use_sim_time` | `true` | Usa el reloj de Gazebo |
| `entity` | `interestelar` | Nombre del modelo en Gazebo |
| `initial_pose_x/y/z/yaw` | `0.0` | Pose inicial del modelo |
| `rsp_frequency` | `30.0` | Frecuencia de `robot_state_publisher` |

**Ejemplos**

```bash
# 🧪 Solo simulación (sin hardware conectado)
ros2 launch interestelar_pkg gz_launch.launch.py hw:=false

# 🔌 Con hardware en otro puerto
ros2 launch interestelar_pkg gz_launch.launch.py port:=/dev/ttyUSB1 baud:=9600
```

---

## 🛠️ Solución de problemas

| Problema | Solución |
|---|---|
| `ModuleNotFoundError: PySide6 / pyqtgraph / numpy` | Activa el venv, instala las dependencias y vuelve a hacer `source config.bash`. |
| Gazebo no carga los *meshes* del robot | Ejecuta `config.bash` **después** de `source install/setup.bash`. |
| `Permission denied: /dev/ttyUSB0` | `sudo usermod -aG dialout $USER` y reinicia la sesión. |
| No llegan datos del satélite | Revisa que `N2YO_API_KEY` esté exportada (`echo $N2YO_API_KEY`) y tu conexión a internet. |
| No tienes el hardware | Lanza con `hw:=false`. |
| `ros2 pkg prefix` falla dentro de `config.bash` | Falta `source install/setup.bash` antes de `config.bash`. |

---

## 🔐 Seguridad

**Nunca subas tu API key al repositorio.** Mantén tu clave real solo en tu máquina local (por ejemplo, en un `config.local.bash` ignorado por git) y, si alguna vez se publicó, **regénérala** en tu panel de N2YO.

---

## 🗺️ Hoja de ruta

- [ ] Selector de satélite con búsqueda por nombre en la GUI
- [ ] Predicción de pasos (*passes*) y alertas
- [ ] Documentar el firmware del PIC16F18446 y el esquema electrónico
- [ ] Añadir licencia y descripción del paquete en `package.xml`

---

## 👤 Autor

**Daniel Robayo** · [@DanielRobayo12](https://github.com/DanielRobayo12)

<div align="center">

*Hecho con 💙 y mirando al cielo 🌌*

</div>
