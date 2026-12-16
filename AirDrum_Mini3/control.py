#!/usr/bin/env python3
"""Mini2: Raspberry Pi controller. No trained model or ML dependencies."""
import argparse
import math
import random
import select
import sys
import socket
import ipaddress
import time

OPS = {'status':1,'start':2,'stop':3,'on':4,'off':5,'blink':6}
LED = {0:'OFF',1:'ON',2:'BLINK'}

def parse(line):
    p=line.strip().split(',')
    try:
        if p[0]=='AD1' and len(p)==13:
            boot,stick,seq,t,*raw,rssi=map(int,p[2:])
            if stick!=1 or len(raw)!=6: return None
            return ('data',seq,t,tuple(v*.000488 for v in raw[:3]),tuple(v*.070 for v in raw[3:]),rssi)
        if p[0]=='ACK' and len(p)==6:
            return ('ack',*map(int,p[1:]))
    except ValueError: pass
    return None

class Controller:
    def __init__(self,ser,threshold):
        self.ser=ser; self.threshold=threshold; self.id=random.randrange(1,2**30)
        self.pending=None; self.auto=False; self.led=None; self.running=None
        self.last_data=0.; self.last_motion=0.; self.latest=None; self.count=0
        self.report_at=time.monotonic()+1; self.buf=b''; self.peak=0.
    def send(self,op):
        if self.pending:
            print('Hay un comando pendiente; espera su ACK.'); return False
        self.id+=1; self.pending=[self.id,op,time.monotonic(),1]
        self.ser.write(f'CMD,{self.id},{op}\n'.encode()); return True
    def ingest(self,line):
        r=parse(line)
        if not r: return
        if r[0]=='ack':
            _,cid,op,ok,running,led=r
            if not self.pending or (cid,op)!=tuple(self.pending[:2]): return
            self.pending=None
            if not ok:
                self.auto=False; self.running=None; self.led=None
                print('ACK ERROR: no se pudo confirmar el cambio físico'); return
            self.running=bool(running); self.led=led
            print(f'ACK id={cid} IMU={"ON" if self.running else "OFF"} LED={LED.get(led,led)}')
        else:
            _,seq,t,a,g,rssi=r
            now=time.monotonic(); self.last_data=now; self.latest=(a,g,rssi); self.count+=1
            mag=math.sqrt(sum(x*x for x in g)); self.peak=max(self.peak,mag)
            if mag>=self.threshold: self.last_motion=now
    def tick(self):
        now=time.monotonic()
        if self.pending and now-self.pending[2]>.7:
            cid,op,_,attempt=self.pending
            if attempt>=4:
                self.pending=None; self.auto=False; self.led=None; self.running=None
                print('SIN ACK: revisa ambos ESP, el firmware y el enlace. Estado desconocido.')
            else:
                self.ser.write(f'CMD,{cid},{op}\n'.encode()); self.pending[2:]=[now,attempt+1]
        if self.auto and not self.pending:
            want=int(now-self.last_data<.5 and now-self.last_motion<.7)
            if self.led!=want: self.send(4 if want else 5)
        if now>=self.report_at:
            if self.latest and self.count:
                a,g,rssi=self.latest
                print(f'IMU {self.count:3d} muestras | A(g) {a[0]:+.2f} {a[1]:+.2f} {a[2]:+.2f} | G(dps) {g[0]:+.1f} {g[1]:+.1f} {g[2]:+.1f} | pico={self.peak:.1f} | RSSI={rssi}')
            else: print('IMU: sin muestras en el último segundo')
            self.report_at=now+1; self.count=0; self.peak=0.
    def command(self,cmd):
        if cmd in OPS:
            if cmd!='status': self.auto=False
            self.send(OPS[cmd])
        elif cmd=='auto':
            if self.pending: print('Espera el ACK anterior'); return
            if not self.running: print('Primero usa start y verifica el ACK'); return
            self.auto=True; self.last_motion=0.; print(f'AUTO: LED ON si |gyro| >= {self.threshold:g} dps, retención 0.7 s')
        elif cmd.startswith('threshold '):
            try:
                v=float(cmd.split()[1]); assert math.isfinite(v) and v>0
                self.threshold=v; print('Umbral:',v,'dps')
            except (ValueError,AssertionError,IndexError): print('Usa threshold 150')
        else: print('Comandos: status / start / stop / on / off / blink / auto / threshold 150 / quit')

class UDPLink:
    def __init__(self, sock):
        self.sock=sock; self.peer=None; self.last_seen=0.
    def write(self,data):
        if self.peer is not None: self.sock.sendto(data,self.peer)
    def receive(self):
        data,peer=self.sock.recvfrom(4096)
        if peer[1]!=5006 or ipaddress.ip_address(peer[0]) not in ipaddress.ip_network('10.42.0.0/24'): return []
        lines=data.decode('ascii','replace').splitlines()
        if not any(l=='HELLO,MINI2,C6' or parse(l) for l in lines): return []
        if self.peer is None or (self.peer!=peer and time.monotonic()-self.last_seen>3):
            self.peer=peer; print('Gateway UDP:',peer)
        if peer!=self.peer: return []
        self.last_seen=time.monotonic()
        return lines

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--bind',default='10.42.0.1'); ap.add_argument('--port',type=int,default=5005); ap.add_argument('--threshold',type=float,default=150); args=ap.parse_args()
    if not math.isfinite(args.threshold) or args.threshold<=0: ap.error('threshold debe ser positivo')
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((args.bind,args.port)); link=UDPLink(sock); c=Controller(link,args.threshold)
        print('AIRDRUM MINI2 | Raspberry Pi | UDP | sin IA'); c.command('help')
        try:
            while True:
                ready,_,_=select.select([sock,sys.stdin],[],[],.05)
                if sock in ready:
                    old=link.peer
                    for line in link.receive(): c.ingest(line)
                    if link.peer!=old:
                        c.pending=None; c.auto=False; c.led=None; c.running=None; c.send(1)
                c.tick()
                if sys.stdin in ready:
                    line=sys.stdin.readline()
                    if not line or line.strip().lower()=='quit': break
                    if link.peer is None: print('Espera HELLO de la C6'); continue
                    c.command(line.strip().lower())
        except KeyboardInterrupt: pass
        finally: print('Control finalizado; la PCB conserva su último estado confirmado.')
if __name__=='__main__': main()
