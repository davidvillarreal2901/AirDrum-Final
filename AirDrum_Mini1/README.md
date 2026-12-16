# AirDrum Mini 1 — Entrenamiento e inferencia en C6

Usa la baqueta C5 existente sin modificar firmware. Recolecta con AirDrum Motion Lab existente y su gateway original, canal 6. El nuevo gateway es independiente; reemplaza temporalmente el firmware de captura de la C6 para mostrar predicciones locales. No requiere Internet ni Mac para inferencia, solo alimentación y una terminal opcional para observar resultados.

## Captura
- Calibra, verifica que la interfaz muestra cero activo. Si se cancela por un hueco, repite quieto. El modelo usa RAW, no orientación.
- Recomendado 5 CSV por clase, cada uno con 5 golpes separados 1 s, inicio y final de 1 s quieto. No golpe: 5 tomas de 10 s, reposo y movimientos sin golpe. Mantén misma mano y montaje.
- Clases: no_golpe, hi_hat, redoblante, tom1, tom2, crash. Mínimo técnico 2 tomas y 5 ventanas utilizables por clase, al menos 3 de entrenamiento. Es un piloto.
- Ruta por defecto ~/Downloads/AirDrum_Motion_Lab/dataset. No incluir datos sintéticos ni sesiones con montaje incompatible.

## Entrenamiento en macOS
Descomprime en Downloads.

```sh
cd ~/Downloads/AirDrum_Mini1/train
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python train.py --dataset ~/Downloads/AirDrum_Motion_Lab/dataset --classes no_golpe,redoblante
```

Para seis clases, omite `--classes`. Si pip no tiene ruedas compatibles para tu Python, prueba Python 3.12 (si ya está instalado: `python3.12 -m venv .venv312`; activa e instala ahí). Si el curso exige TensorFlow, usa un entorno compatible que tenga TensorFlow instalado, añade `--backend tensorflow` al mismo comando. Se guarda también model.keras. El gateway ejecuta una implementación C de las capas densas y softmax, no TFLite Micro. No se afirma cumplimiento si la rúbrica exige TFLite Micro específicamente.

Se generan `gateway_c6_nn/main/model.h` y `model.json` con pesos y evaluación por toma. No hay modelo precargado ni datos reales en este ZIP. El script imprime ventanas/picos de cada archivo. Si hay muy pocos, revisa los golpes o el umbral de 45 dps (`--threshold 30` por ejemplo, ajusta solo tras inspección). El umbral y confianza (0.65 por defecto) se exportan con el modelo. No reajustes repetidamente basándote en las tomas de prueba si quieres una medida independiente. El resultado es clasificación offline de ventanas, no precisión de detección en vivo.

## Programar C6
Cierra Motion Lab (Ctrl+C) para liberar el puerto. Deja la C5 encendida. Con el modelo ya exportado, otra terminal:

```sh
. '/Users/david/.espressif/tools/activate_idf_v6.1.sh'
cd ~/Downloads/AirDrum_Mini1/gateway_c6_nn
ls /dev/cu.*
idf.py set-target esp32c6
idf.py -p /dev/cu.usbmodem11201 flash monitor
```

Comprueba el nombre del puerto de la C6. Ejemplo de salida ilustrativa:

```
# AIRDRUM NN READY ch=6 classes=2 threshold=45.0 dps confidence=0.65
# STICK CONNECTED ...
PRED,redoblante,0.923,peak_dps=312.0,t_us=...
```

No se imprimen predicciones durante reposo sin picos: el detector inhibe inferencia. `no_golpe` se puede imprimir ante un gesto candidato rechazado por la red; `incierto` indica confianza baja. Hay mensajes periódicos de estado. Golpes demasiado rápidos pueden omitirse por un período refractario de 60 muestras (~250 ms). No es aún firmware musical de baja latencia. Se requieren 16 muestras posteriores al pico (~67 ms) antes de clasificar, además de radio y procesamiento.

## Cómo funciona
48 muestras de seis ejes, aproximadamente 200 ms nominales. 42 características (media por 4 bloques de 12 muestras y mínimo, máximo, desviación estándar global por eje), estandarización, MLP 42→32→16→K, ReLU y softmax. Picos de velocidad angular >= umbral, máximo local ±8 muestras, ventana con pico en índice 31. La C6 reproduce el algoritmo de selección en flujo continuo. No golpe incluye ventanas de fondo además de picos. Se interpolan huecos de hasta 4 muestras; se reinicia la ventana por huecos mayores, tiempos fuera de tolerancia o saturación. La evaluación separa archivos completos, no ventanas al azar. Una sola baqueta, primera MAC recibida; no enviar otra durante esta prueba.

## Volver a capturar
```sh
cd ~/Downloads/AirDrum_Motion_Lab/gateway_c6
idf.py -p /dev/cu.usbmodem11201 flash
```
Cierra antes el monitor NN. Abre Motion Lab original; el C5 no necesita ser reprogramado.

## Validación realizada
Pruebas sintéticas externas del entrenamiento binario y de seis clases, exportación de pesos, paridad Python/C con compilador de escritorio. No se adjuntan CSV sintéticos ni modelo sintético. No se compiló el firmware para ESP-IDF ni se probó físicamente en C6 en este entorno. La opción TensorFlow es opcional y no se ejecutó aquí. La precisión real queda pendiente de datos y prueba con hardware.
