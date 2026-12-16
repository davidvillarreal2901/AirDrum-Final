#!/usr/bin/env python3
from pathlib import Path
from getpass import getpass
import json
p=getpass('Contraseña WPA2 de AirDrum-Lab: ')
if not (8<=len(p)<=63 and all(32<=ord(c)<=126 for c in p)):
    raise SystemExit('Usa la contraseña WPA2 ASCII de 8 a 63 caracteres.')
path=Path(__file__).resolve().parent/'gateway_c6/main/net_config.h'
path.write_text('#pragma once\n#define AD_WIFI_SSID "AirDrum-Lab"\n#define AD_WIFI_PASSWORD '+json.dumps(p)+'\n#define AD_PI_IP "10.42.0.1"\n#define AD_PI_PORT 5005\n#define AD_GATEWAY_PORT 5006\n')
print('Configuración local escrita. No compartas net_config.h con la contraseña.')
