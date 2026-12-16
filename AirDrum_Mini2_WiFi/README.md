# AirDrum Mini 2 — Wi-Fi + ESP-NOW (sin IA)

C5 ↔ ESP-NOW canal 6 ↔ C6 STA ↔ UDP/Wi-Fi canal 6 ↔ Raspberry Pi 5 AP.
La Pi recibe los seis canales, decide el estado del LED y envía comandos de control del IMU. No requiere cable de datos ni Internet. Los ESP requieren alimentación independiente. La C5 y C6 se programan inicialmente por USB.

## Raspberry: antes de cambiar el Wi-Fi
Desde el Mac, con la Pi en su red habitual:
```
ssh airdrum@airdrum.local 'mkdir -p ~/AirDrum_Mini2_WiFi'
scp ~/Downloads/AirDrum_Mini2_WiFi/raspberry/control.py airdrum@airdrum.local:~/AirDrum_Mini2_WiFi/
```
En la Pi (terminal local o Ethernet recomendado):
```
nmcli connection show AirDrum-Lab
sudo nmcli connection up AirDrum-Lab
ip -4 addr show wlan0
```
El perfil existente debe ser AP WPA2, banda bg, canal 6, IP 10.42.0.1/24. Activarlo por SSH Wi-Fi desconecta la sesión; conecta el Mac al hotspot AirDrum-Lab y vuelve a entrar con `ssh airdrum@10.42.0.1`. Si necesitas consultar la contraseña localmente: `sudo nmcli --show-secrets -g 802-11-wireless-security.psk connection show AirDrum-Lab`. No la compartas.
Para restaurar la red anterior: `sudo nmcli connection up netplan-wlan0-DAVID` (la sesión se desconectará).

## Firmware en el Mac
```
cd ~/Downloads/AirDrum_Mini2_WiFi
python3 configure_wifi.py
. '/Users/david/.espressif/tools/activate_idf_v6.1.sh'
export PATH="$HOME/.espressif/tools/riscv32-esp-elf/esp-15.2.0_20251204/riscv32-esp-elf/bin:$PATH"
cd stick_c5
ls /dev/cu.*
idf.py set-target esp32c5 && idf.py -p /dev/cu.usbmodem101 flash
cd ../gateway_c6
ls /dev/cu.*
idf.py set-target esp32c6 && idf.py -p /dev/cu.usbmodem11201 flash monitor
```
Verifica los puertos y cambia si es necesario. Si ya grabaste C5 Mini2 USB, no es necesario reprogramarla: el código de C5 es idéntico. Si C5 conserva Mini1, sí hay que grabarla para poder recibir comandos. Gateway espera IP DHCP antes de iniciar UDP. La contraseña queda en `gateway_c6/main/net_config.h` y en el firmware compilado: no compartas esos archivos con credenciales. El ZIP no contiene contraseña.

## Control desde Pi
```
cd ~/AirDrum_Mini2_WiFi
python3 control.py
```
Solo biblioteca estándar. Espera `Gateway UDP: ('10.42.0.x', 5006)` y `ACK ... IMU=ON LED=BLINK`. Pi escucha UDP 5005, C6 5006. Envía `status`, `on`, `off`, `blink`, `stop`, `start`, `threshold 150`, `auto`, `quit`. ACK confirma el comando recibido; para start/stop verifica registros del IMU. LED se verifica visualmente. Si no hay ACK se reintenta hasta cuatro veces; no se confirma un estado no verificado. `auto` decide desde la Pi mediante umbral angular y retención 700 ms. No hay red neuronal. UDP no garantiza entrega; la telemetría es best effort. ESP-NOW usa broadcast sin cifrado; filtrado de MAC/IP no equivale a autenticación. Usar solo red de laboratorio de confianza.

La prueba anterior de latencia se hizo con C3, no con C6 ni con los dos enlaces juntos. Firmware Wi-Fi aún no compilado ni probado en hardware; pruebas locales de sintaxis Python y transporte UDP simulado. No modifica Mini1. Restaurar Mini1: regrabar su firmware C6 NN y, para reproducir exactamente esa versión, el stick C5 original de Motion Lab.
