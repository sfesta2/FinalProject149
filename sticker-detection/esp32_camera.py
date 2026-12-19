"""Wireless ESP32 inference adapter for existing --external-stickers missions."""
import argparse,base64,json,time
from pathlib import Path
from urllib.request import urlopen
from esp32_protocol import decode_frame,mission_result,MODEL_SHA,MAC

def main():
    import cv2,numpy as np,rclpy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from cv_bridge import CvBridge
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',required=True)
    parser.add_argument('--detector',choices=['onboard','yolo'],default='onboard')
    parser.add_argument('--test-frames',type=int,default=0,help='Record only; never publish mission detections')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if args.test_frames and args.output is None:parser.error('--test-frames requires --output')
    if args.output:args.output.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=rclpy.create_node('esp32_mission_camera');qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    image_pub=node.create_publisher(Image,'/camera/image_raw',qos);result_pub=node.create_publisher(String,'/maze/stickers',qos)
    bridge=CvBridge();detector=None
    if args.detector=='yolo':
        from local_yolo import StickerDetector
        detector=StickerDetector()
    records=[];last_frame=-1;last_timestamp=-1;failures=0
    try:
        with urlopen(args.url.rstrip('/')+'/status',timeout=5) as response:status=json.load(response)
        if status.get('mac')!=MAC or status.get('model_sha256')!=MODEL_SHA:raise ValueError('Wrong deployed camera/model')
        print(json.dumps({'event':'ready','url':args.url,'model_sha256':MODEL_SHA,'detector':args.detector}),flush=True)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0)
            stamp=node.get_clock().now().nanoseconds;started=time.monotonic()
            try:
                with urlopen(args.url.rstrip('/')+'/mission/frame',timeout=5) as response:body=response.read(2_000_001)
                if len(body)>2_000_000:raise ValueError('Oversized response')
                meta,jpeg=decode_frame(body)
                if meta['frame']<=last_frame or meta['timestamp_us']<=last_timestamp:raise ValueError('Repeated frame or device reboot')
                last_frame,last_timestamp=meta['frame'],meta['timestamp_us']
                image=cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
                if image is None or image.shape!=(240,320,3):raise ValueError('Invalid JPEG pixels')
                result=mission_result(meta,jpeg,stamp)
                if detector is not None:
                    # Match the original driver resize and relay JPEG80 path for the A/B backend.
                    large=cv2.resize(image,(640,480));ok,encoded=cv2.imencode('.jpg',large,[cv2.IMWRITE_JPEG_QUALITY,80])
                    if not ok:raise ValueError('Relay JPEG failed')
                    decoded=cv2.imdecode(encoded,cv2.IMREAD_COLOR);boxes=detector.detect(decoded);selected=max(boxes,key=lambda b:b['confidence'],default=None)
                    result.update(frame_size=[640,480],detections=boxes,selected=selected,found=selected is not None,source='original_yolo_on_esp32_image')
                    result.pop('jpeg',None)
                    if selected:result['jpeg']=base64.b64encode(encoded).decode('ascii')
                elapsed=(time.monotonic()-started)*1000
                record=dict(frame=meta['frame'],timestamp_us=meta['timestamp_us'],elapsed_ms=elapsed,result=result,device_metadata=meta)
                record['result']=dict(result);record['result'].pop('jpeg',None);records.append(record)
                print(json.dumps({'event':'frame',**record}),flush=True)
                if args.output:
                    (args.output/f'frame-{meta["frame"]:05d}.jpg').write_bytes(jpeg)
                    (args.output/'results.json').write_text(json.dumps(records,indent=2)+'\n')
                if not args.test_frames:
                    msg=bridge.cv2_to_imgmsg(cv2.resize(image,(640,480)),encoding='bgr8');msg.header.stamp.sec=stamp//10**9;msg.header.stamp.nanosec=stamp%10**9;msg.header.frame_id='camera';image_pub.publish(msg)
                    if result_pub.get_subscription_count():result_pub.publish(String(data=json.dumps(result)))
                failures=0
            except (OSError,ValueError) as exc:
                failures+=1;node.get_logger().error(str(exc))
                if failures>=3:raise
            if args.test_frames and len(records)>=args.test_frames:break
            time.sleep(max(0,1-(time.monotonic()-started)))
    finally:
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
