# AirDrum Mini 3 — Raspberry Pi entrena e infiere

Usa C5 y C6 con firmware Mini2 WiFi (sin cambios). Raspberry AP AirDrum-Lab, 10.42.0.1, UDP 5005; gateway 5006. No necesita Internet durante entrenamiento/inferencia si numpy y scikit-learn ya están instalados. Un solo proceso puede usar UDP 5005: cerrar control.py del Mini2 con quit.

## Mac (conectado al hotspot)
Descomprimir ZIP en Downloads y copiar:
```
scp -r ~/Downloads/AirDrum_Mini3 airdrum@10.42.0.1:~/
scp -r ~/Downloads/AirDrum_Motion_Lab/dataset airdrum@10.42.0.1:~/AirDrum_Mini3/
ssh airdrum@10.42.0.1
```
## Raspberry
```
cd ~/AirDrum_Mini3
source ~/airdrum-env/bin/activate
python -c 'import numpy, sklearn; print(numpy.__version__, sklearn.__version__)'
find dataset -name '*.csv' | wc -l
python train.py --dataset dataset
python live.py
```
Si faltan dependencias, con la Raspberry en una red con Internet ejecutar `python -m pip install -r requirements.txt` dentro de un entorno virtual; luego regresar al hotspot. Si no existe el entorno, `python3 -m venv --system-site-packages .venv` y `source .venv/bin/activate`. El entrenamiento escribe model.npz, model.h y model.json. El archivo npz contiene parámetros NumPy, sin pickle. Scikit-learn por defecto; TensorFlow opcional con `--backend tensorflow` si está instalado (entrenamiento requiere paquete compatible, no es necesario para la demostración).

## Prueba
Esperar HELLO/ACK, escribir status, start si IMU apagado, mover la baqueta. PRED etiqueta, confianza, pico, tiempo de sensor y tiempo de extracción de características + inferencia (no latencia extremo a extremo). Los comandos Mini2 siguen disponibles. `nn off`, `nn on`, `stats`, `quit`. `auto` conserva lógica por umbral independiente de la NN. No golpe e incierto no generan MIDI. El detector usa 48 muestras, centro 31, radio 8, cooldown de 60 muestras (~250 ms), interpolación de huecos cortos; el contexto posterior de 16 muestras implica ~67 ms de espera nominal más transporte. No es todavía una solución de baja latencia profesional ni de golpes rápidos.

## Salida musical
Por defecto, cada golpe aceptado produce un evento General MIDI de percusión registrado en performance.mid al salir con quit o Ctrl+C. Se sobrescribe en cada ejecución; usar --record-midi otro.mid para conservar tomas. MIDI en tiempo real opcional: `python live.py --midi` crea puerto virtual AirDrum con mido y python-rtmidi (requiere ALSA sequencer disponible y un sintetizador conectado; instalar paquetes con Internet). Audio de demostración sin dependencias en Mac: desde otra terminal del Mac, `cd ~/Downloads/AirDrum_Mini3 && python3 mac_audio.py`, obtener IP del Mac con `ipconfig getifaddr en0` (verificar interfaz Wi-Fi si es distinta); iniciar en Raspberry `python live.py --audio-host IP_DEL_MAC`. El Mac recibe mensajes MIDI crudos de 3 bytes por UDP 5007, NO RTP-MIDI; sintetiza muestras de percusión originales y las reproduce con afplay. No requiere DAW. Permitir tráfico local si macOS solicita permiso. MIDI file y virtual MIDI son independientes del audio por UDP. La reproducción afplay es para demo, no optimizada para latencia.

## Límites
Se probó localmente entrenamiento/exportación con datos sintéticos, equivalencia numérica de features e inferencia, detección de picos e interpolación, archivo MIDI y generación WAV. No se ha probado en la Pi real, no incluye el dataset real ni pesos entrenados por el usuario. Exactitud previa 62.7% no garantiza exactitud nueva o en vivo. Una baqueta; comunicación no cifrada ESP-NOW como en Mini2; red de laboratorio. Para volver a Mini2, cerrar live.py y ejecutar control.py original, sin reprogramar. No compartir credenciales de Wi-Fi.
