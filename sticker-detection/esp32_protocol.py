"""Validated ESP32 camera response -> existing mission result envelope; no ROS or hardware I/O."""
import base64,hashlib,json,math,struct
MAC='80:45:6b:cf:d1:90'
MODEL_SHA='87d0260d141131289e39971538341cf2e5b9a6139528c2a11b33bdbda734a0ea'
LABELS={1:'stocking',2:'candy',3:'flower',4:'circle'}

def decode_frame(body):
    if len(body)<4:raise ValueError('Truncated frame prefix')
    length=struct.unpack('!I',body[:4])[0]
    if not 1<=length<=65536 or len(body)<4+length:raise ValueError('Invalid metadata length')
    meta=json.loads(body[4:4+length]);jpeg=body[4+length:]
    if meta.get('mac')!=MAC or meta.get('model_sha256')!=MODEL_SHA:raise ValueError('Unexpected camera/model identity')
    if (meta.get('width'),meta.get('height'))!=(320,240):raise ValueError('Unexpected image dimensions')
    if len(jpeg)!=meta.get('jpeg_bytes') or not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9') or hashlib.sha256(jpeg).hexdigest()!=meta.get('jpeg_sha256'):raise ValueError('JPEG length/hash differs')
    if type(meta.get('frame')) is not int or type(meta.get('timestamp_us')) is not int or meta['timestamp_us']<=0:raise ValueError('Invalid capture sequence/timestamp')
    if not isinstance(meta.get('detections'),list):raise ValueError('Invalid detections')
    return meta,jpeg

def mission_result(meta,jpeg,stamp_ns):
    boxes=[]
    for item in meta['detections']:
        category=item.get('category');confidence=item.get('confidence');xyxy=item.get('xyxy')
        if category not in LABELS or item.get('label')!=LABELS[category]:raise ValueError('Unexpected active class')
        if not isinstance(confidence,(int,float)) or not math.isfinite(confidence) or not .4<=confidence<=1:raise ValueError('Invalid detection confidence')
        if not isinstance(xyxy,list) or len(xyxy)!=4 or not all(isinstance(x,(float,int)) and math.isfinite(x) for x in xyxy):raise ValueError('Invalid box')
        x1,y1,x2,y2=xyxy
        if not 0<=x1<x2<=320 or not 0<=y1<y2<=240:raise ValueError('Box outside source image')
        cx,cy=(x1+x2)/2,(y1+y2)/2
        boxes.append(dict(**{'class':LABELS[category]},confidence=confidence,xyxy=xyxy,center_px=[cx,cy],offset_px=[cx-160,cy-120]))
    selected=max(boxes,key=lambda b:b['confidence'],default=None)
    result=dict(stamp_ns=stamp_ns,frame_size=[320,240],detections=boxes,selected=selected,found=selected is not None,source='esp32_qat',model_sha256=MODEL_SHA,device_frame=meta['frame'])
    if selected is not None:result['jpeg']=base64.b64encode(jpeg).decode('ascii')
    return result
