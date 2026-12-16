# AirDrum Motion Lab — Rev. 1

Prueba de adquisición inalámbrica: PCB AirDrum Rev.2 (ESP32-C5-MINI-1U-N4 + LSM6DSV32X) → ESP-NOW → ESP32-C6 Super Mini → USB → interfaz local en Mac/Raspberry Pi. No usa Arduino, router, internet ni servicios externos. La aplicación captura, no entrena aún.

## 1. Montaje

- C5: LED GPIO6, SDA GPIO2, SCL GPIO3; dirección I2C esperada 0x6A; 0x6B alternativa. Conecta la antena externa de 2,4 GHz compatible al módulo C5 antes de activar la radio.
- C6: no requiere sensores ni cableado entre placas; solo su USB de datos al Mac. Se presupone USB Serial/JTAG nativo (no un puente UART lento). Las dos placas deben compartir canal 6, banda de 2,4 GHz, **no** necesitan unir GND entre sí por ser inalámbricas.
- Alimenta cada placa por su entrada de alimentación apropiada; no conectes 5 V al rail de 3,3 V ni combines USB con fuente externa sin confirmar el circuito. Conserva el proyecto diagnóstico `~/AirDrum_HW_Test` intacto.
- ESP-NOW broadcast para la primera prueba; no cifrado, sin ACK de aplicación. En producción conviene unicast y autenticación si procede. No conecta a un AP.

## 2. Programar gateway C6 primero

Descomprime en `~/Downloads/AirDrum_Motion_Lab` y mantén la estructura de carpetas, incluyendo `shared`. Cierra otros monitores (`Ctrl+]` en ESP-IDF) antes de abrir el puerto. Conecta SOLO C6 al Mac.

```bash
. '/Users/david/.espressif/tools/activate_idf_v6.1.sh'
cd ~/Downloads/AirDrum_Motion_Lab/gateway_c6
ls /dev/cu.*
idf.py set-target esp32c6
idf.py -p /dev/cu.usbmodem101 flash monitor
```

Sustituye el puerto por el que corresponda; el ejemplo no afirma que C6 tenga el mismo número que C5. Espera `# AIRDRUM C6 READY ch=6 MAC=...`. Cierra el monitor (Ctrl+]). Si falla el modo automático, usa BOOT/RESET del devkit. El tamaño de flash C6 queda al valor predeterminado del SDK: comprueba el chip físico si aparece advertencia. La C5 se configura explícitamente para 4 MB.

## 3. Programar baqueta C5

Desconecta C6; conecta C5 por USB, antena instalada, verifica el puerto y ejecuta:

```bash
cd ~/Downloads/AirDrum_Motion_Lab/stick_c5
ls /dev/cu.*
idf.py set-target esp32c5
idf.py -p /dev/cu.usbmodem101 flash monitor
```

Debe aparecer `IMU 0x6a, 240 Hz, +/-16g, +/-2000dps` y cada 5 s `acquired=... i2c_errors=... dropped_batches=...`. LED parpadea incluso si el IMU no se detecta. Si falla I2C, revisa la alimentación y TP6/TP7; prueba provisionalmente `scl_speed_hz=100000` en main.c. La configuración se verifica leyendo los registros. No volver a flashear para reconectar: `idf.py -p PUERTO monitor` basta. Cierra el monitor con Ctrl+].

Al flashear después de modificar código no repitas `set-target`; `idf.py -p PUERTO flash` recompila lo necesario. Los dos proyectos son independientes. Para la segunda baqueta, cambia `STICK_ID` a 2; el host actual muestra una baqueta por sesión (MAC de la primera que llega o `--source`).

## 4. Prueba de enlace

Conecta C6 al Mac, deja C5 alimentada por USB de datos o alimentación compatible independiente. Si ambos están conectados al Mac verifica qué puerto es C6, desconectándolo y volviéndolo a conectar. En la carpeta gateway, con el monitor abierto deberían verse líneas:

```
AD1,44bd8dcdfbac,123456,1,42,1234567,50,-100,2050,0,1,-5,-48
```

Ejemplo ilustrativo, no medición real. Campos: versión, MAC, boot ID, stick ID, secuencia, timestamp C5 en µs, AX AY AZ GX GY GZ RAW y RSSI. Cierra el monitor antes de abrir la app. Si el puerto está ocupado: `lsof /dev/cu.usbmodem101 /dev/tty.usbmodem101` y cierra solo el proceso identificado. Si el LED no arranca autónomamente, vuelve a comprobar ENABLE/3V3 antes de modificar firmware.

## 5. Interfaz

En una terminal nueva del Mac (no necesita ESP-IDF):

```bash
cd ~/Downloads/AirDrum_Motion_Lab/host
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python motion_lab.py --list
python motion_lab.py --port /dev/cu.usbmodem101
```

La página abre en `http://127.0.0.1:8765/`. Si no, ábrela manualmente. El servidor escucha exclusivamente en localhost. Cierra con Ctrl+C. El puerto debe ser C6, no C5. La consola USB nativa CDC no queda limitada a 115200 bps físicos; si el devkit usa puente UART, adapta firmware y baud antes de transmitir este volumen.

Para ver la interfaz sin hardware ni dependencias: `python3 motion_lab.py --demo`. Es un movimiento sintético y no puede generar dataset real. En Raspberry Pi se usa el mismo código, normalmente con `/dev/ttyACM0`; si falta permiso agrega el usuario al grupo `dialout` y vuelve a iniciar sesión. En Pi sin GUI, `--no-browser` y desde Mac `ssh -L 8765:127.0.0.1:8765 usuario@host` para abrir la página local del Mac.

## 6. Cero, captura y dataset

- Coloca la baqueta en la postura inicial repetible, quieta. Pulsa **Calibrar y establecer cero**. Se estima offset medio del giro y se fija el cuaternión inicial. Espera confirmación. Si rechaza, estabiliza y repite; en demo aprovecha los primeros tres segundos o los últimos segundos del ciclo.
- El acelerómetro conserva gravedad y no se calibra completamente con una sola postura. El modelo 3D gira sobre un pivote fijo; eje longitudinal ilustrativo X. Yaw deriva sin referencia externa; los ángulos no son posición. La fusión es complementaria, no una solución de navegación; el filtro evita corrección fuerte durante aceleraciones grandes. No integra posición.
- Selecciona participante pseudónimo, mano y clase. Graba una toma de una sola clase. Para inicio, haz un golpe aislado por toma con 0,5–1 s antes y después; para `no_golpe` incluye reposo y movimientos que no sean golpes. También permite series de la misma clase. Botón Marcar evento guarda una marca manual aproximada en la próxima muestra (no es ground truth de precisión).
- Cada toma genera CSV + JSON en `dataset/` junto al proyecto, con RAW, g, °/s, giro corregido, cuaternión relativo, timestamp, secuencia, RSSI, huecos, saturación, etiqueta, mano y participante; JSON contiene metadatos. Separa sesiones y manos. Si se reinicia la baqueta o se pierde el enlace, se cierra la toma; un hueco breve queda marcado. No cambies escala/ODR sin actualizar constantes de firmware, host y metadatos.
- Antes de entrenar comprueba frecuencia efectiva y huecos. Las lecturas usan DRDY por polling a 1 ms, no FIFO; si hay datos sobrescritos antes de la lectura, la secuencia sola no los detecta, por eso también hay intervalos largos y tasa efectiva. Los timestamps son de lectura en C5 (no del instante exacto de conversión ni de reloj sincronizado entre baquetas). Si necesitas simultaneidad o muestreo robusto a 480 Hz, usa FIFO/interrupts y sincronización entre nodos.
- Inicialmente 240 Hz, 4 muestras por paquete (~16,7 ms por paquete, la primera espera ~12,5 ms), rango ±16 g y ±2000 °/s. Se seleccionó para captura, no para cumplir aún latencia de ejecución musical. El rango digital usa las sensibilidades nominales 0,488 mg/LSB y 70 mdps/LSB. Si hay saturación ajusta rango y repite datos. El RSSI no es latencia.
- La clase es etiqueta de toma, no etiqueta exacta de cada muestra. Segmenta ventanas alrededor de golpes y separa train/validation/test por toma/sesión/participante; no repartir ventanas vecinas aleatoriamente. Empezar con 30–50 tomas por clase por mano como piloto; después ampliar. No se ha conectado el notebook previo en esta versión.

## 7. Validación y límites

Pruebas locales `python -m unittest -v` dentro de `host`: parser, orientación, calibración, CSV/metadatos, marcas, pérdida, saturación y protección contra demo. El protocolo C se comprueba con tamaño de muestra 24 B y paquete 108 B. Se requiere compilar ambos firmwares en el ESP-IDF 6.1 del usuario y medir radio/USB/IMU físicamente; no se afirma que el hardware ya esté probado. No se mide latencia extremo a extremo todavía. El gateway receptor copia en una cola y transmite texto; bajo carga o sin USB puede perder muestras. La lectura serial se reintenta en el mismo puerto; si cambia su nombre, reinicia el host con el nuevo puerto. Para entrenar utiliza una sola baqueta por vez en esta versión.

Referencias técnicas:
- ST LSM6DSV32X, DS13511 Rev.2: https://www.st.com/resource/en/datasheet/lsm6dsv32x.pdf (sensibilidad pág. 12; CTRL1/2, CTRL3, CTRL6, CTRL8 y STATUS_REG págs. 65–77).
- Espressif ESP-NOW C5: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c5/api-reference/network/esp_now.html
- Espressif ESP-NOW C6: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/api-reference/network/esp_now.html
