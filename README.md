# AirDrum — Sistemas Embebidos

Tres miniproyectos de percusión aérea: una baqueta ESP32-C5 con IMU LSM6DSV32X, gateway ESP32-C6 Super Mini y Raspberry Pi 5.

| Carpeta | Función |
| --- | --- |
| AirDrum_Motion_Lab | Captura IMU, visualización y dataset real |
| AirDrum_Mini1 | Entrenamiento en PC e inferencia en C6 |
| AirDrum_Mini2_WiFi | Control inalámbrico de IMU y LED desde Pi, sin IA |
| AirDrum_Mini3 | Entrenamiento e inferencia en Raspberry, MIDI y audio opcional |

Las carpetas shared son parte de cada firmware. No mover archivos internos por separado.

## Preparación en Linux (Debian/Ubuntu)

Instala Git, Python 3 con venv y ESP-IDF 6.1 con sus toolchains para esp32c5 y esp32c6 (mediante el instalador oficial/SDK, no Arduino IDE). Activa el SDK en la terminal según la ruta de tu instalación (por ejemplo, `source ~/esp/esp-idf/export.sh` en una instalación manual).

```bash
sudo apt update
sudo apt install git python3 python3-venv python3-pip pulseaudio-utils alsa-utils
sudo usermod -aG dialout "$USER"
```

Cierra sesión y vuelve a entrar para aplicar el grupo dialout. Si los puertos pertenecen a otro grupo, verifica con `ls -l /dev/ttyACM*`. Identifica cada placa desconectando una y listando las demás. En Linux suelen ser /dev/ttyACM0, /dev/ttyACM1 o /dev/ttyUSB0; también puedes usar /dev/serial/by-id/. En macOS usa `ls /dev/cu.*`.

Clona el repositorio en una ruta sin espacios, por ejemplo ~/AirDrum_Final. A partir de su raíz, define:

```bash
export ROOT="$PWD"
export C5=/dev/ttyACM0
export C6=/dev/ttyACM1
```

Sustituye los puertos por los reales. Usa una terminal con ESP-IDF para compilar y otra para Python. En la terminal ESP-IDF verifica `idf.py --version` y `riscv32-esp-elf-gcc --version`. No reutilices build ni venv de distinto equipo o ruta; se regeneran. No necesitas Internet para ejecutar las demos cuando herramientas y dependencias ya estén instaladas.

## Motion Lab (captura y entrenamiento)

Terminal ESP-IDF:

```bash
cd "$ROOT/AirDrum_Motion_Lab/stick_c5"
idf.py set-target esp32c5
idf.py -p "$C5" flash
cd "$ROOT/AirDrum_Motion_Lab/gateway_c6"
idf.py set-target esp32c6
idf.py -p "$C6" flash
```

Terminal Python (define ROOT y C6 también aquí):

```bash
cd "$ROOT/AirDrum_Motion_Lab/host"
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python motion_lab.py --port "$C6"
```

Abrir http://127.0.0.1:8765. Para probar la interfaz sin hardware: `python motion_lab.py --demo` (no usar esos datos sintéticos para entrenar). Dataset real: `AirDrum_Motion_Lab/dataset`.

## Mini 1 — Entrenar en PC, inferir en C6

El entrenamiento es opcional si ya existe el modelo entrenado (model.h y model.json). Si falta, en terminal Python:

```bash
cd "$ROOT/AirDrum_Mini1/train"
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python train.py --dataset "$ROOT/AirDrum_Motion_Lab/dataset"
```

En terminal ESP-IDF:

```bash
cd "$ROOT/AirDrum_Motion_Lab/stick_c5"
idf.py set-target esp32c5
idf.py -p "$C5" flash
cd "$ROOT/AirDrum_Mini1/gateway_c6_nn"
idf.py set-target esp32c6
idf.py -p "$C6" flash monitor
```

C5 envía los seis ejes por ESP-NOW; C6 detecta golpes y ejecuta la MLP exportada en C. Ver las líneas PRED en el monitor. Salir con Ctrl+].

## Mini 2 y Mini 3 — Red y firmware común

Raspberry Pi: hotspot AirDrum-Lab, 2,4 GHz, canal 6, IP 10.42.0.1/24, WPA2. Si ya existe el perfil:

```bash
sudo nmcli connection up AirDrum-Lab
```

Entrar por SSH desde el computador unido a ese hotspot: `ssh airdrum@10.42.0.1`. Si la Pi estaba en otra red, levantar el hotspot puede cerrar la sesión SSH. Para una Pi nueva, crear el perfil desde una terminal local o Ethernet:

```bash
sudo nmcli connection add type wifi ifname wlan0 con-name AirDrum-Lab ssid AirDrum-Lab
sudo nmcli connection modify AirDrum-Lab 802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled wifi-sec.key-mgmt wpa-psk
sudo nmcli --ask connection up AirDrum-Lab
```

Si se solicita una contraseña, usar la elegida para el laboratorio. No almacenar la contraseña en Git.

En el PC, terminal ESP-IDF:

```bash
cd "$ROOT/AirDrum_Mini2_WiFi"
python3 configure_wifi.py
cd stick_c5
idf.py set-target esp32c5
idf.py -p "$C5" flash
cd ../gateway_c6
idf.py set-target esp32c6
idf.py -p "$C6" flash monitor
```

Escribe en el configurador la contraseña real del hotspot. Genera net_config.h (excluido de Git). Después de flashear, C5 y C6 pueden alimentarse independientemente; no se necesita cable entre ellos ni con la Pi. El USB sirve para flasheo/monitor/alimentación. Los datos viajan por ESP-NOW y UDP.

### Mini 2: control sin IA

Copia el programa desde el PC a una Pi que ya tenga la red configurada:

```bash
ssh airdrum@10.42.0.1 'mkdir -p ~/AirDrum_Mini2_WiFi'
scp "$ROOT/AirDrum_Mini2_WiFi/raspberry/control.py" airdrum@10.42.0.1:~/AirDrum_Mini2_WiFi/
ssh airdrum@10.42.0.1
cd ~/AirDrum_Mini2_WiFi
python3 control.py
```

Escribir dentro del programa: status, on, off, blink, stop, start, threshold 150, auto, quit. Esperar ACK. Raspberry recibe datos IMU, decide y controla LED/sensor mediante C6. La Pi no necesita red neuronal.

### Mini 3: IA en Raspberry

El firmware C5/C6 y el hotspot son los mismos del Mini2. Primero salir de control.py con quit para liberar UDP 5005.

Desde el PC (esto copia la versión limpia sin entornos de Python):

```bash
scp -r "$ROOT/AirDrum_Mini3" airdrum@10.42.0.1:~/
```

Si la carpeta de Mini3 no contiene el dataset, copiarlo también:

```bash
scp -r "$ROOT/AirDrum_Motion_Lab/dataset" airdrum@10.42.0.1:~/AirDrum_Mini3/
```

En la Raspberry:

```bash
cd ~/AirDrum_Mini3
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
# Solo si no hay model.npz o quieres reentrenar:
# python train.py --dataset dataset
python live.py
```

Si el entorno ~/airdrum-env ya existe y contiene dependencias, puedes activarlo en vez de crear otro. El entrenamiento genera model.npz, model.h y model.json. Comandos: nn on, nn off, stats, los comandos de Mini2 y quit. Al salir se guarda performance.mid.

Audio de demostración opcional: en el PC, conectado a AirDrum-Lab, ejecuta `python3 audio.py` desde AirDrum_Mini3. En Linux usa paplay si está disponible, o aplay (sin volumen por golpe). En macOS utiliza afplay. La inferencia sigue ocurriendo en Raspberry. El PC debe permitir UDP 5007. Averigua la IP del equipo en 10.42.0.0/24 con `ip -4 addr` (Linux) o `ipconfig getifaddr en0` (Mac, si en0 es Wi-Fi). En la Pi:

```bash
python live.py --audio-host IP_DEL_PC
```

Sustituye IP_DEL_PC por la IP real. No hay que flashear al cambiar entre Mini2 y Mini3. No ejecutes los dos programas a la vez.

## Límites y reproducibilidad

La red fue entrenada con datos de una sola baqueta. La precisión offline anterior fue 62,7% sobre ventanas de tomas no vistas; no equivale a precisión en vivo. El detector necesita contexto posterior y el audio por procesos externos es una aproximación de demo, no de baja latencia. El nuevo reproductor Linux debe probarse con el equipo real. Las dependencias y herramientas se instalan por arquitectura y sistema operativo; los pesos y los CSV sí son portables.

No subir contraseñas, archivos .env, directorios build, venv ni binarios del SDK. Conserva los datos y modelos entrenados, y comprueba su procedencia antes de compartirlos.
