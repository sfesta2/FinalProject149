import hashlib,json,struct,unittest
from esp32_protocol import decode_frame,mission_result,MAC,MODEL_SHA
class ProtocolTests(unittest.TestCase):
 def frame(self):
  jpeg=b'\xff\xd8test\xff\xd9';meta=dict(mac=MAC,model_sha256=MODEL_SHA,width=320,height=240,frame=1,timestamp_us=2000,jpeg_bytes=len(jpeg),jpeg_sha256=hashlib.sha256(jpeg).hexdigest(),detections=[dict(category=1,label='stocking',confidence=.8,xyxy=[10,20,100,200])]);return meta,jpeg
 def encode(self,m,j):
  data=json.dumps(m).encode();return struct.pack('!I',len(data))+data+j
 def test_onboard_coordinates_and_photo_use_same_frame(self):
  m,j=self.frame();meta,jpeg=decode_frame(self.encode(m,j));r=mission_result(meta,jpeg,1234);self.assertEqual(r['selected']['class'],'stocking');self.assertEqual(r['selected']['center_px'],[55,110]);self.assertEqual(r['selected']['offset_px'],[-105,-10]);self.assertEqual(r['stamp_ns'],1234);self.assertTrue(r['jpeg'])
 def test_hash_and_length_fail_before_publishing(self):
  m,j=self.frame()
  for bad in [self.encode(m,j[:-1]),self.encode(m,j+b'x'),b'\x00\x01',self.encode(m,j.replace(b'test',b'xxxx'))]:
   with self.assertRaises(ValueError):decode_frame(bad)
 def test_model_and_class_mismatch_fail(self):
  m,j=self.frame();m['model_sha256']='old-model'
  with self.assertRaises(ValueError):decode_frame(self.encode(m,j))
  m,j=self.frame();m['detections'][0]['category']=0
  with self.assertRaises(ValueError):mission_result(m,j,1234)
 def test_empty_result_does_not_forge_successful_photo(self):
  m,j=self.frame();m['detections']=[];r=mission_result(m,j,1234);self.assertFalse(r['found']);self.assertNotIn('jpeg',r)
if __name__=='__main__':unittest.main()
