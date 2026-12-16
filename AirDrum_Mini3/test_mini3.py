import pathlib,tempfile,unittest,types
import numpy as np
from train import features
from live import Model,Detector,Output
from mac_audio import make
class Tests(unittest.TestCase):
    def test_model_detector_midi(self):
        with tempfile.TemporaryDirectory() as d:
            p=pathlib.Path(d); path=p/'model.npz'; rng=np.random.default_rng(1)
            w=[rng.normal(0,.1,(42,32)),rng.normal(0,.1,(32,16)),rng.normal(0,.1,(16,2))];b=[np.zeros(32),np.zeros(16),np.array([0.,5.])]
            np.savez(path,labels=['no_golpe','redoblante'],mean=np.zeros(42),scale=np.ones(42),threshold=45.,confidence=.65,**{f'w{i}':x for i,x in enumerate(w,1)},**{f'b{i}':x for i,x in enumerate(b,1)})
            model=Model(path); window=rng.normal(0,500,(48,6));z=features(window)
            for ww,bb in zip(w[:2],b[:2]):z=np.maximum(0,z@ww+bb)
            z=z@w[2]+b[2];z=np.exp(z-z.max());z/=z.sum();self.assertAlmostEqual(model.predict(window)[1],z.max())
            preds=[];det=Detector(model,lambda *a:preds.append(a))
            for i in range(150):
                if i==15:continue
                g=3000 if i in (50,120) else 0
                det.ingest(f'AD1,44bd8dcdfbac,1,1,{i},{i*4270},0,0,2048,{g},0,0,-35')
            self.assertEqual(det.missing,1);self.assertEqual(len(preds),2);self.assertTrue(all(a[0]=='redoblante' for a in preds))
            output=Output(types.SimpleNamespace(midi=False,audio_host=None,record_midi=p/'test.mid'));output.hit('redoblante',240);output.hit('no_golpe',100);output.close();self.assertTrue((p/'test.mid').read_bytes().startswith(b'MThd'));self.assertEqual(len(output.events),2)
            make(p/'test.wav',38);self.assertTrue((p/'test.wav').read_bytes().startswith(b'RIFF'))
if __name__=='__main__':unittest.main()
