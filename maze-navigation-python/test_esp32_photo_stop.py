"""ESP32 result crosses the real photo-stop state machine; all robot methods mocked."""
import base64,json,sys,unittest
from pathlib import Path
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'sticker-detection'))
from esp32_protocol import mission_result
from test_sticker_camera import PhotoStopTest
from sticker_camera import SETTLE_NS
class ESP32MissionContractTest(unittest.TestCase):
 def setup_case(self):
  case=PhotoStopTest();case.setUp();self.addCleanup(case.doCleanups);case.camera.local=False
  case.mission.position=(1,0);case.mission.state='CHECK_TARGET';case.mission.step();self.assertEqual(case.mission.state,'SEARCH_STICKER');case.spawn.assert_not_called();return case
 def test_fresh_device_result_saves_photo_and_resumes_existing_mission(self):
  c=self.setup_case();c.clock.nanoseconds+=SETTLE_NS+1
  meta=dict(frame=7,detections=[dict(category=1,label='stocking',confidence=.8,xyxy=[20,10,250,230])]);r=mission_result(meta,base64.b64decode(c.jpeg),c.clock.nanoseconds)
  c.camera.receive(Mock(data=json.dumps(r)));c.mission.step();self.assertEqual(c.mission.state,'CHECK_TARGET');self.assertEqual(c.mission.remaining,());self.assertEqual(c.mission.pictures[0]['class'],'stocking');self.assertTrue(c.mission.pictures[0]['image']);c.robot.sendPictures.assert_called_once()
 def test_old_device_photo_cannot_complete_target(self):
  c=self.setup_case();stamp=c.clock.nanoseconds;c.clock.nanoseconds+=3*10**9
  r=mission_result(dict(frame=1,detections=[dict(category=1,label='stocking',confidence=.8,xyxy=[20,10,250,230])]),base64.b64decode(c.jpeg),stamp)
  c.camera.receive(Mock(data=json.dumps(r)));c.mission.step();self.assertEqual(c.mission.state,'SEARCH_STICKER');self.assertEqual(len(c.mission.remaining),1);c.robot.sendPictures.assert_not_called()
if __name__=='__main__':unittest.main()
