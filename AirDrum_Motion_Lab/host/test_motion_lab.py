import unittest, math, tempfile, pathlib, csv, json
from motion_lab import Lab, parse, rotate, tilt, orientation_step, euler, ID, FIELDS, A_SCALE
class LabTests(unittest.TestCase):
    def test_parser(self):
        self.assertEqual(parse('AD1,abcdef123456,5,1,42,1000,1,2,3,4,5,6,-48'),('abcdef123456',5,1,42,1000,[1,2,3,4,5,6],-48))
        self.assertIsNone(parse('I (1) Boot log'))
        self.assertIsNone(parse('AD1,abcdef123456,5,1,42,1000,99999,2,3,4,5,6,-48'))
    def test_math(self):
        q=tilt((0,.5,math.sqrt(.75))); self.assertAlmostEqual(rotate(q,(0,.5,math.sqrt(.75)))[2],1,places=8)
        q=ID
        for i in range(240): q=orientation_step(q,(0,0,1),(0,0,90),1/240)
        self.assertAlmostEqual(euler(q)[2],90,places=6)
    def test_calibration_capture(self):
        with tempfile.TemporaryDirectory() as d:
            lab=Lab(d); seq=0
            def feed(seq,boot=1,raw=None): lab.ingest(('abcdef123456',boot,1,seq,round(seq*1e6/240),raw or [0,0,round(1/A_SCALE),2,-3,1],-50))
            feed(seq); lab.action({'action':'zero'})
            for seq in range(1,483): feed(seq)
            self.assertTrue(lab.calibrated); self.assertAlmostEqual(lab.bias[0],.14)
            self.assertAlmostEqual(lab.last['angles'][0],0,places=5)
            lab.action({'action':'start','label':'hi_hat','hand':'derecha','participant':'P01'})
            feed(483); lab.action({'action':'mark'}); feed(485,raw=[0,0,2049,32764,0,0]); feed(485)
            lab.action({'action':'stop'}); path=next(pathlib.Path(d).glob('*.csv'))
            with path.open() as f: rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),2); self.assertEqual(list(rows[0]),FIELDS); self.assertEqual(rows[1]['marker'],'1'); self.assertEqual(rows[1]['gap_before'],'1'); self.assertEqual(rows[1]['saturated'],'1'); self.assertEqual(rows[1]['gx_raw'],'32764'); self.assertEqual(lab.duplicates,1)
            meta=json.loads(path.with_suffix('.json').read_text()); self.assertEqual(meta['rows'],2); self.assertEqual(meta['missing'],1)
            feed(0,boot=2); self.assertFalse(lab.calibrated)
    def test_demo_block(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError): Lab(d,demo=True).action({'action':'start'})
if __name__=='__main__': unittest.main()
