#!/usr/bin/env python3
"""Run Mini1's exact feature pipeline and trained MLP on the Pi via Mini2 UDP."""
import argparse, collections, math, pathlib, select, socket, sys, time, struct
import numpy as np
from control import Controller, UDPLink, parse

NOTES={'hi_hat':42,'redoblante':38,'tom1':50,'tom2':45,'crash':49}
class Model:
    def __init__(self,path):
        with np.load(path,allow_pickle=False) as d:
            self.labels=d['labels'].tolist(); self.mean=d['mean']; self.scale=d['scale']
            self.w=[d[f'w{i}'] for i in (1,2,3)];self.b=[d[f'b{i}'] for i in (1,2,3)]
            self.threshold=float(d['threshold']);self.confidence=float(d['confidence'])
        if self.mean.shape!=(42,) or self.scale.shape!=(42,) or np.any(self.scale<=0): raise ValueError('Modelo invalido')
        if self.labels[0]!='no_golpe' or any(x not in NOTES and x!='no_golpe' for x in self.labels): raise ValueError('Clases invalidas')
    def predict(self,w):
        x=np.asarray(w,dtype=np.float64)/32768.
        f=np.concatenate([x.reshape(4,12,6).mean(axis=1).ravel(),x.min(axis=0),x.max(axis=0),x.std(axis=0)])
        z=(f-self.mean)/self.scale
        for w,b in zip(self.w[:2],self.b[:2]): z=np.maximum(0,z@w+b)
        z=z@self.w[2]+self.b[2]; z=np.exp(z-z.max()); z/=z.sum(); i=int(z.argmax())
        return self.labels[i],float(z[i])


class TensorFlowModel(Model):
    def __init__(self, path):
        super().__init__(path)
        import tensorflow as tf

        self.tf = tf
        keras_path = pathlib.Path(path).with_suffix(".keras")
        self.net = tf.keras.models.load_model(
            str(keras_path), compile=False
        )

        expected = [a for pair in zip(self.w, self.b) for a in pair]
        actual = self.net.get_weights()

        if len(actual) != len(expected) or any(
            not np.allclose(a, b)
            for a, b in zip(actual, expected)
        ):
            raise ValueError("Los modelos Keras y NPZ no coinciden")

        self.forward = tf.function(
            lambda x: self.net(x, training=False),
            input_signature=[
                tf.TensorSpec((1, 42), tf.float32)
            ]
        )

        self.forward(tf.zeros((1, 42), dtype=tf.float32))

        print("Inferencia activa con TensorFlow", tf.__version__)

    def predict(self, w):
        x = np.asarray(w, dtype=np.float64) / 32768.0

        f = np.concatenate([
            x.reshape(4, 12, 6).mean(axis=1).ravel(),
            x.min(axis=0),
            x.max(axis=0),
            x.std(axis=0)
        ])

        z = ((f - self.mean) / self.scale).astype(np.float32)

        tensor = self.tf.convert_to_tensor(z[None, :])
        probs = self.forward(tensor).numpy()[0]

        i = int(np.argmax(probs))
        return self.labels[i], float(probs[i])


class Detector:
    def __init__(self,model,emit):
        self.model=model;self.emit=emit;self.window=collections.deque(maxlen=48);self.prev=None;self.last=60;self.missing=0;self.resets=0;self.samples=0
    def reset(self):
        self.prev=None;self.window.clear();self.last=60;self.resets+=1
    def push(self,x,t):
        self.window.append(x);self.last+=1
        if len(self.window)<48 or self.last<60:return
        w=np.asarray(self.window); e=np.linalg.norm(w[23:40,3:]*.070,axis=1);peak=float(e[8])
        if peak<self.model.threshold or peak<e.max():return
        self.last=0;start=time.perf_counter_ns();label,confidence=self.model.predict(w);elapsed=(time.perf_counter_ns()-start)/1e6
        self.emit(label if confidence>=self.model.confidence else 'incierto',confidence,peak,t,elapsed)
    def ingest(self,line):
        p=line.strip().split(',')
        if len(p)!=13 or p[0]!='AD1':return
        try: boot,stick,seq,t,*raw,rssi=map(int,p[2:]);x=np.asarray(raw,dtype=float)
        except ValueError:return
        if stick!=1 or len(x)!=6:return
        key=(p[1],boot); self.samples+=1
        if np.any(np.abs(x)>=32760):self.reset();return
        if self.prev is not None:
            k,oldseq,oldt,oldx=self.prev;step=(seq-oldseq)&0xffffffff;dt=t-oldt
            if k!=key:self.reset()
            elif not step or step>0x7fffffff or dt<=0:return
            else:
                self.missing+=step-1
                if step>5 or not 2000*step<=dt<=6500*step:self.reset()
                else:
                    for j in range(1,step):self.push(oldx+(x-oldx)*j/step,oldt+dt*j//step)
        self.push(x,t);self.prev=(key,seq,t,x)

# General MIDI percussion channel 10 (zero-based 9), one-shot note events.
def vlq(n):
    b=[n&127];n>>=7
    while n:b.insert(0,(n&127)|128);n>>=7
    return bytes(b)
class Output:
    def __init__(self,args):
        self.events=[];self.start=time.monotonic();self.midi=None;self.sock=None;self.dest=None;self.path=args.record_midi
        if args.midi:
            import mido
            self.mido=mido;self.midi=mido.open_output('AirDrum',virtual=True)
        if args.audio_host:
            self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.dest=(args.audio_host,5007)
    def hit(self,label,peak):
        if label not in NOTES:return
        note=NOTES[label];velocity=max(25,min(127,round(peak/8)))
        t=round((time.monotonic()-self.start)*1000);self.events.extend([(t,bytes([0x99,note,velocity])),(t+80,bytes([0x89,note,0]))])
        if self.midi:
            self.midi.send(self.mido.Message('note_on',channel=9,note=note,velocity=velocity))
            # GM drums are one-shot; note-off does not sustain a percussion voice.
            self.midi.send(self.mido.Message('note_off',channel=9,note=note,velocity=0))
        if self.sock:self.sock.sendto(bytes([0x99,note,velocity]),self.dest)
    def close(self):
        if self.midi:self.midi.close()
        if self.sock:self.sock.close()
        if self.path:
            # 500 ticks per quarter and default 500000 us per quarter: 1 tick/ms.
            track=bytearray();last=0
            for t,msg in sorted(self.events,key=lambda e:e[0]):track+=vlq(t-last)+msg;last=t
            track+=b'\x00\xff\x2f\x00';p=pathlib.Path(self.path);p.write_bytes(b'MThd'+struct.pack('>IHHH',6,0,1,500)+b'MTrk'+struct.pack('>I',len(track))+track)
            print(f'MIDI guardado: {p} ({len(self.events)//2} golpes aceptados)')

class Live(Controller):
    def __init__(self,link,model,output):
        super().__init__(link,150);self.nn=True;self.output=output;self.detector=Detector(model,self.emit);self.predictions=0
    def emit(self,label,confidence,peak,t,elapsed):
        self.predictions+=1; print(f'PRED,{label},{confidence:.3f},peak_dps={peak:.1f},t_us={t},infer_ms={elapsed:.3f}',flush=True)
        self.output.hit(label,peak)
    def ingest(self,line):
        super().ingest(line)
        if self.nn:self.detector.ingest(line)
    def command(self,cmd):
        if cmd in ('nn on','nn off'):
            self.nn=cmd=='nn on';self.detector.reset();print('NN:',self.nn)
        elif cmd=='stats':print(f'NN predictions={self.predictions} samples={self.detector.samples} missing={self.detector.missing} resets={self.detector.resets}')
        elif cmd=='help':
            super().command(cmd);print('Extras: nn on / nn off / stats')
        else:
            if cmd in ('start','stop'):self.detector.reset()
            super().command(cmd)

def main():
    p=argparse.ArgumentParser();p.add_argument('--model',default='model.npz');p.add_argument('--bind',default='10.42.0.1');p.add_argument('--port',type=int,default=5005);p.add_argument('--record-midi',default='performance.mid');p.add_argument('--midi',action='store_true',help='Puerto MIDI virtual ALSA mediante mido/rtmidi');p.add_argument('--audio-host',help='IP del Mac con mac_audio.py');a=p.parse_args()
    model=TensorFlowModel(a.model)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((a.bind,a.port));out=Output(a);link=UDPLink(sock);c=Live(link,model,out)
        print(f'AIRDRUM MINI3 | inferencia EN RASPBERRY | clases={model.labels}');c.command('help')
        try:
            while True:
                ready,_,_=select.select([sock,sys.stdin],[],[],.05)
                if sock in ready:
                    old=link.peer;lines=link.receive()
                    if link.peer!=old:
                        c.pending=None;c.auto=False;c.led=None;c.running=None;c.detector.reset();c.send(1)
                    for line in lines:c.ingest(line)
                c.tick()
                if sys.stdin in ready:
                    line=sys.stdin.readline()
                    if not line or line.strip().lower()=='quit':break
                    if link.peer is None:print('Espera HELLO de la C6');continue
                    c.command(line.strip().lower())
        except KeyboardInterrupt:pass
        finally:out.close()
if __name__=='__main__':main()
