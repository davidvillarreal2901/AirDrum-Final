#!/usr/bin/env python3
"""AirDrum capture server. Only pyserial is required for real hardware."""
import argparse, collections, csv, datetime, json, math, os, pathlib, re, statistics, threading, time, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse
ROOT = pathlib.Path(__file__).resolve().parent
LABELS = ('no_golpe','hi_hat','redoblante','tom1','tom2','crash')
A_SCALE, G_SCALE, ODR = .000488, .070, 240
ID = (1.,0.,0.,0.)
def norm(v): return math.sqrt(sum(x*x for x in v))
def unit(v):
    n=norm(v); return tuple(x/n for x in v) if n>1e-12 else ID

def mul(q,r):
    w,x,y,z=q; a,b,c,d=r
    return (w*a-x*b-y*c-z*d,w*b+x*a+y*d-z*c,w*c-x*d+y*a+z*b,w*d+x*c-y*b+z*a)
def conj(q): return (q[0],-q[1],-q[2],-q[3])
def rotate(q,v): return mul(mul(q,(0.,*v)),conj(q))[1:]
def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def tilt(a):
    if norm(a)<.1: return ID
    u=unit(a); w=1+u[2]
    return unit((w,u[1],-u[0],0.)) if w>1e-8 else (0.,1.,0.,0.)
def euler(q):
    w,x,y,z=q
    return tuple(math.degrees(a) for a in (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1,min(1,2*(w*y-z*x)))),math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))))
def orientation_step(q,a,g,dt):
    # Body -> world. Correct tilt using gravity only near 1 g and at moderate angular rate.
    omega=tuple(math.radians(x) for x in g)
    if .85<norm(a)<1.15 and norm(g)<250:
        error=cross(unit(a),rotate(conj(q),(0.,0.,1.)))
        omega=tuple(x+1.8*y for x,y in zip(omega,error))
    rate=norm(omega)
    if rate<1e-12: return q
    half=rate*dt/2; dq=(math.cos(half),*(math.sin(half)*x/rate for x in omega))
    return unit(mul(q,dq))
def parse(line):
    v=line.strip().split(',')
    if len(v)!=13 or v[0]!='AD1' or not re.fullmatch(r'[0-9a-fA-F]{12}',v[1]): return None
    try: boot,stick,seq,t,*rest=map(int,v[2:])
    except ValueError: return None
    if not(0<=boot<2**32 and 0<=stick<=255 and 0<=seq<2**32 and t>=0 and len(rest)==7 and all(-32768<=x<=32767 for x in rest[:6]) and -128<=rest[6]<=127): return None
    return v[1].lower(),boot,stick,seq,t,rest[:6],rest[6]
FIELDS=['host_time_ns','source_mac','boot_id','stick_id','seq','t_us','ax_raw','ay_raw','az_raw','gx_raw','gy_raw','gz_raw','ax_g','ay_g','az_g','gx_dps','gy_dps','gz_dps','gx_corrected_dps','gy_corrected_dps','gz_corrected_dps','roll_deg','pitch_deg','yaw_deg','qw','qx','qy','qz','rssi_dbm','gap_before','timing_gap','saturated','marker','label','take_id','participant','hand','gyro_bias_x_dps','gyro_bias_y_dps','gyro_bias_z_dps','nominal_odr_hz','accel_range_g','gyro_range_dps']
class Lab:
    def __init__(self,output,source=None,demo=False):
        self.lock=threading.RLock(); self.output=pathlib.Path(output); self.output.mkdir(parents=True,exist_ok=True)
        self.source=source; self.demo=demo; self.boot=None; self.stick=None; self.seq=None; self.t=None
        self.last_seen=0.; self.history=collections.deque(maxlen=1200); self.recent=collections.deque(maxlen=1000)
        self.q=ID; self.ref=ID; self.bias=(0.,0.,0.); self.calibrated=False; self.cal=None; self.cal_start=None
        self.received=0; self.missing=0; self.saturated=0; self.timing=0; self.duplicates=0; self.last=None
        self.status='Esperando datos'; self.serial_status='Demo sintética' if demo else 'Buscando C6'; self.take=None; self.last_file=''; self.pending_marker=0
    def stop(self,reason='Captura guardada'):
        if self.take:
            t=self.take; self.take=None; t['file'].close(); self.last_file=t['path'].name; self.pending_marker=0
            meta={k:v for k,v in t.items() if k not in ('file','writer','path')}
            meta.update(reason=reason,ended_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),demo=self.demo)
            t['path'].with_suffix('.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False),encoding='utf-8')
        self.status=reason
    def ingest(self,s):
        mac,boot,stick,seq,t,raw,rssi=s; now=time.monotonic()
        with self.lock:
            if self.source is None: self.source=mac
            if mac!=self.source: return
            if self.boot!=boot:
                if self.take: self.stop('La baqueta reinició; toma cerrada')
                self.boot=boot; self.stick=stick; self.seq=None; self.t=None; self.calibrated=False; self.cal=None; self.q=self.ref=ID; self.bias=(0.,0.,0.); self.history.clear(); self.recent.clear()
                self.received=self.missing=self.timing=self.saturated=self.duplicates=0; self.status='Nueva sesión: calibrar en reposo'
            gap=0; dt=0.; timing=0
            if self.seq is not None:
                step=(seq-self.seq)&0xffffffff
                if step==0 or step>0x7fffffff or t<=self.t: self.duplicates+=1; return
                gap=step-1; dt=(t-self.t)/1e6; timing=int(dt>2.2/ODR)
            a=tuple(x*A_SCALE for x in raw[:3]); g=tuple(x*G_SCALE for x in raw[3:]); corrected=tuple(x-y for x,y in zip(g,self.bias))
            if self.t is None: self.q=tilt(a)
            elif dt <= 0.05:
                self.q = orientation_step(self.q, a, corrected, dt)

            elif self.cal is None:
                if dt <= 0.12 and self.last is not None:
                    previous_a = self.last['a']
                    previous_g = self.last['g']

                    steps = max(1, math.ceil(dt * ODR))

                    for k in range(steps):
                        alpha = (k + 0.5) / steps

                        ai = tuple(
                            x + alpha * (y - x)
                            for x, y in zip(previous_a, a)
                        )

                        gi = tuple(
                            x + alpha * (y - x)
                            for x, y in zip(previous_g, corrected)
                        )

                        self.q = orientation_step(
                            self.q, ai, gi, dt / steps
                        )

                else:
                    self.status = 'Interrupcion superior a 120 ms: recalibrar'
                    self.calibrated = False

            self.seq=seq; self.t=t; self.last_seen=now; self.received+=1; self.missing+=gap; self.timing+=timing
            sat=int(any(abs(x)>=32760 for x in raw)); self.saturated+=sat
            if self.cal is not None:
                if norm(g)>12 or not .85<norm(a)<1.15:
                    self.cal=None; self.cal_start=None; self.status='Calibración cancelada: mantén la baqueta quieta y repite'
                else:
                    if self.cal_start is None: self.cal_start=t
                    self.cal.append((a,g))
                    if t-self.cal_start>=2_000_000:
                        if len(self.cal)<350: self.status='Calibración rechazada: frecuencia insuficiente'; self.cal=None
                        else:
                            av=tuple(statistics.mean(v[0][i] for v in self.cal) for i in range(3)); gv=tuple(statistics.mean(v[1][i] for v in self.cal) for i in range(3))
                            spread=max(statistics.pstdev(v[0][i] for v in self.cal) for i in range(3))
                            if spread>.025: self.status='Calibración rechazada: movimiento durante el cero'
                            else:
                                self.bias=gv; self.q=tilt(av); self.ref=self.q; self.calibrated=True; self.status='Cero establecido; yaw relativo'
                            self.cal=None
                    corrected=tuple(x-y for x,y in zip(g,self.bias))
            qrel=unit(mul(conj(self.ref),self.q)); angles=euler(qrel)
            self.recent.append((t,now)); self.history.append([t,*a,*corrected]); self.last={'a':a,'g':corrected,'raw':raw,'angles':angles,'q':qrel,'rssi':rssi,'sat':sat}
            if self.take:
                take=self.take; marker=self.pending_marker; self.pending_marker=0
                row=[time.time_ns(),mac,boot,stick,seq,t,*raw,*a,*g,*corrected,*angles,*qrel,rssi,gap,timing,sat,marker,take['label'],take['take_id'],take['participant'],take['hand'],*self.bias,ODR,16,2000]
                take['writer'].writerow(row); take['rows']+=1; take['missing']+=gap; take['timing_gaps']+=timing; take['saturated']+=sat
                if marker: take['markers']+=marker
                if take['rows']%240==0: take['file'].flush()
    def action(self,d):
        with self.lock:
            op=d.get('action'); online=time.monotonic()-self.last_seen<1
            if op=='zero':
                if self.take or not online: raise ValueError('Detén la captura y conecta la baqueta antes de calibrar')
                self.cal=[]; self.cal_start=None; self.calibrated=False; self.status='Mantén quieta la baqueta durante 2 segundos'
            elif op=='start':
                if self.demo: raise ValueError('La demo no genera dataset real')
                if self.take or not online or not self.calibrated or self.cal is not None: raise ValueError('Conecta y calibra antes de grabar')
                label=d.get('label'); hand=d.get('hand',''); participant=str(d.get('participant','')).strip()[:64]
                if label not in LABELS or hand not in ('derecha','izquierda') or not participant: raise ValueError('Completa clase, mano y participante')
                key=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ'); path=self.output/f'{label}_{key}.csv'; f=path.open('x',newline='',encoding='utf-8'); writer=csv.writer(f); writer.writerow(FIELDS)
                self.take=dict(file=f,writer=writer,path=path,take_id=key,label=label,participant=participant,hand=hand,rows=0,missing=0,timing_gaps=0,saturated=0,markers=0,source_mac=self.source,boot_id=self.boot,started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),gyro_bias_dps=self.bias,reference_quaternion=self.ref,odr_hz=ODR,accel_range_g=16,gyro_range_dps=2000)
                self.status='Grabando '+label
            elif op=='stop': self.stop()
            elif op=='mark':
                if not self.take: raise ValueError('Inicia una captura primero')
                self.pending_marker+=1
            else: raise ValueError('Acción desconocida')
            return {'ok':True}
    def snapshot(self):
        with self.lock:
            now=time.monotonic(); online=now-self.last_seen<1
            if not online and self.take: self.stop('Sin datos: toma cerrada automáticamente')
            if not online and self.cal is not None: self.cal=None; self.status='Calibración cancelada: sin datos'
            rr=[v for v in self.recent if now-v[1]<2]; hz=(len(rr)-1)/(rr[-1][1]-rr[0][1]) if len(rr)>1 and rr[-1][1]>rr[0][1] else 0
            device_hz=(len(rr)-1)*1e6/(rr[-1][0]-rr[0][0]) if len(rr)>1 and rr[-1][0]>rr[0][0] else 0
            return dict(online=online,demo=self.demo,source=self.source,stick=self.stick,serial=self.serial_status,status=self.status,calibrated=self.calibrated,calibrating=self.cal is not None,last=self.last,history=list(self.history),hz=round(device_hz,1),host_hz=round(hz,1),received=self.received,missing=self.missing,timing=self.timing,saturated=self.saturated,duplicates=self.duplicates,recording=bool(self.take),rows=self.take['rows'] if self.take else 0,file=self.take['path'].name if self.take else self.last_file)
def serial_loop(lab,port):
    import serial
    while True:
        try:
            with serial.Serial(port,115200,timeout=.3,exclusive=True) as ser:
                with lab.lock: lab.serial_status='USB abierto: '+port
                buf=bytearray()
                while True:
                    b=ser.read(ser.in_waiting or 1)
                    if not b: continue
                    buf.extend(b)
                    while b'\n' in buf:
                        line,_,rest=buf.partition(b'\n'); buf=bytearray(rest)
                        if line.startswith(b'# LINK '):
                            with lab.lock:
                                lab.serial_status = (
                                    'USB abierto: ' + port + ' | '
                                    + line.decode('ascii','ignore').strip()
                                )
                            continue

                        s=parse(line.decode('ascii','ignore'))
                        if s: lab.ingest(s)
                    if len(buf)>4096: buf.clear()
        except (serial.SerialException,OSError) as e:
            with lab.lock:
                if lab.take: lab.stop('USB desconectado; toma cerrada')
                lab.serial_status=str(e)
            time.sleep(1)
def demo_loop(lab):
    t0=time.monotonic(); seq=0
    while True:
        t=seq/ODR; phase=t%10; theta=.65*math.sin(2*math.pi*(phase-3)/3) if 3<phase<9 else 0.; rate=.65*2*math.pi/3*math.cos(2*math.pi*(phase-3)/3) if 3<phase<9 else 0.
        a=(0,math.sin(theta),math.cos(theta)); g=(math.degrees(rate),0,0)
        raw=[round(x/A_SCALE) for x in a]+[round(x/G_SCALE) for x in g]
        lab.ingest(('deadbeef0001',1,1,seq,round(t*1e6),raw,-42)); seq+=1; time.sleep(max(0,t0+seq/ODR-time.monotonic()))
def make_handler(lab):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def reply(self,obj,status=200):
            data=json.dumps(obj,allow_nan=False,separators=(',',':')).encode(); self.send_response(status); self.send_header('Content-Type','application/json'); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(data))); self.end_headers(); self.wfile.write(data)
        def do_GET(self):
            p=urlparse(self.path).path
            if p=='/api/state': self.reply(lab.snapshot())
            elif p=='/':
                data=(ROOT/'index.html').read_bytes(); self.send_response(200); self.send_header('Content-Type','text/html; charset=utf-8'); self.send_header('Content-Length',str(len(data))); self.end_headers(); self.wfile.write(data)
            else: self.send_error(404)
        def do_POST(self):
            if self.path!='/api/action': self.send_error(404); return
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<4096: raise ValueError('Solicitud inválida')
                self.reply(lab.action(json.loads(self.rfile.read(n))))
            except (ValueError,TypeError,KeyError,OSError) as e: self.reply({'ok':False,'error':str(e)},400)
    return Handler

def main():
    p=argparse.ArgumentParser(); p.add_argument('--port'); p.add_argument('--list',action='store_true'); p.add_argument('--demo',action='store_true'); p.add_argument('--source',help='MAC de la baqueta, sin dos puntos'); p.add_argument('--output',default=str(ROOT.parent/'dataset')); p.add_argument('--http',type=int,default=8765); p.add_argument('--no-browser',action='store_true'); args=p.parse_args()
    if args.list:
        from serial.tools import list_ports
        for port in list_ports.comports(): print(port.device,port.description,port.hwid)
        return
    if not args.demo and not args.port: p.error('Indica --port o usa --demo. Usa --list para ver puertos.')
    if args.source: args.source=args.source.replace(':','').lower()
    lab=Lab(args.output,args.source,args.demo); server=ThreadingHTTPServer(('127.0.0.1',args.http),make_handler(lab))
    threading.Thread(target=demo_loop if args.demo else serial_loop,args=(lab,) if args.demo else (lab,args.port),daemon=True).start()
    url=f'http://127.0.0.1:{args.http}'; print('AirDrum Motion Lab:',url,'\nDataset:',lab.output,'\nCtrl+C para salir',flush=True)
    if not args.no_browser: webbrowser.open(url)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        with lab.lock: lab.stop('Servidor cerrado')
        server.server_close()
if __name__=='__main__': main()
