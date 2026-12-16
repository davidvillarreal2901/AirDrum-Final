#!/usr/bin/env python3
"""Optional macOS audio monitor. UDP payload is a raw 3-byte MIDI note-on, not RTP-MIDI."""
import math, random, socket, subprocess, tempfile, wave, struct, pathlib
NAMES={42:'hi_hat',38:'redoblante',50:'tom1',45:'tom2',49:'crash'}
def make(path,note):
    rng=random.Random(note);fs=22050;duration={42:.12,38:.22,50:.28,45:.33,49:.75}[note];prev=0.;phase=0.;out=[]
    for i in range(int(fs*duration)):
        t=i/fs;noise=rng.uniform(-1,1);hp=noise-prev;prev=noise
        if note in (42,49):v=.48*hp*math.exp(-t/(.025 if note==42 else .20))+.08*math.sin(2*math.pi*3231*t)*math.exp(-t/.07)
        else:
            f={38:180,50:150,45:105}[note];phase+=2*math.pi*f*(1+.45*math.exp(-t/.035))/fs;v=.72*math.sin(phase)*math.exp(-t/.075)+(.5 if note==38 else .15)*noise*math.exp(-t/.045)
        out.append(round(24000*max(-1,min(1,v))*min(1,t/.001)))
    with wave.open(str(path),'wb') as w:w.setparams((1,2,fs,0,'NONE','not compressed'));w.writeframes(struct.pack('<'+'h'*len(out),*out))
def main():
    with tempfile.TemporaryDirectory() as d,socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        paths={n:pathlib.Path(d)/f'{name}.wav' for n,name in NAMES.items()}
        for n,p in paths.items():make(p,n)
        s.bind(('0.0.0.0',5007));voices=[];print('Mac audio: UDP 5007, espera golpes de la Raspberry',flush=True)
        try:
            while True:
                b,peer=s.recvfrom(64)
                if peer[0]!='10.42.0.1' or len(b)!=3 or b[0]!=0x99 or b[1] not in paths or not 1<=b[2]<=127:continue
                voices=[v for v in voices if v.poll() is None]
                if len(voices)>=8:voices.pop(0).terminate()
                voices.append(subprocess.Popen(['/usr/bin/afplay','-v',str(b[2]/127),str(paths[b[1]])]));print(NAMES[b[1]],b[2],flush=True)
        except KeyboardInterrupt:pass
        finally:
            for v in voices:
                if v.poll() is None:v.terminate()
if __name__=='__main__':main()
