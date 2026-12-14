# Fixed overhead camera; robot connection is optional.
import argparse, json, time, sys
from pathlib import Path
import cv2 as cv
import numpy as np

# Load files beside the script, even when it is run from another folder.
ROOT=Path(__file__).resolve().parent
CFG=json.loads((ROOT/'settings.json').read_text())
CAL=ROOT/'camera_map.json'
L,B,R,T=CFG['rectangle_mm']
MARKS=np.float32([[L,B],[R,B],[R,T],[L,T],CFG['check_mm']])
DROP=np.array(CFG['drop_mm'],float)
# Retain the whole 25 mm top face even at a corner (half diagonal 17.7 mm).
PAD=40  # 20 mm at 2 px/mm
W,H=2*(R-L)+2*PAD,2*(T-B)+2*PAD
COLORS=['red','green','blue']
WIN='BlockPicker'
# Robot +Y points up in the preview, while image row numbers grow down.
def pix(p):
    return PAD+round(2*(p[0]-L)),PAD+round(2*(T-p[1]))

def mapping(points):
    a=np.float32(points)
    if not cv.isContourConvex(a[:4]) or cv.contourArea(a[:4])<5000:
        raise ValueError('Check corner order or enlarge the camera view of the work area.')
    # Fit using the four corners; the fifth click is only an accuracy check.
    m=cv.getPerspectiveTransform(a[:4],np.float32([pix(p) for p in MARKS[:4]]))
    pred=cv.perspectiveTransform(a[4:].reshape(1,1,2),m)[0,0]
    err=np.linalg.norm(pred-pix(MARKS[4]))/2
    if not np.isfinite(err) or err>CFG['max_check_error_mm']:
        raise ValueError(f'Check error {err:.2f} mm. Repeat calibration.')
    return m,float(err)

def text(img,msg,y,x=8):
    for col,w in [((0,0,0),3),((255,255,255),1)]:
        cv.putText(img,msg,(x,y),cv.FONT_HERSHEY_SIMPLEX,.50,col,w,cv.LINE_AA)

def read(cap):
    ok,img=cap.read()
    if not ok:raise RuntimeError('No camera frame. Check --camera and close other camera apps.')
    return img

def calibrate(cap,identity):
    points=[]
    def click(event,x,y,flags,param):
        if event==cv.EVENT_LBUTTONDOWN and len(points)<5:points.append([x,y])
        if event==cv.EVENT_RBUTTONDOWN and points:points.pop()
    cv.setMouseCallback(WIN,click)
    while len(points)<5:
        img=read(cap)
        i=len(points)
        text(img,f'{i+1}/5 Click TOP center at X,Y = {tuple(map(int,MARKS[i]))} mm',22)
        text(img,'Right click: undo    Q: cancel',43)
        for j,p in enumerate(points):
            cv.circle(img,p,4,(0,255,255),2)
            text(img,str(j+1),p[1]-5,p[0])
        cv.imshow(WIN,img)
        if cv.waitKey(20)&255 in (27,113):return
    _,err=mapping(points)
    CAL.write_text(json.dumps(dict(identity=identity,points=points),indent=2))
    print(f'Saved calibration. Independent check error: {err:.2f} mm')

def detect(board,color,visible=None):
    hsv=cv.cvtColor(board,cv.COLOR_BGR2HSV)
    mask=np.zeros(board.shape[:2],np.uint8)
    # Combine the selected color bands. Red wraps around the hue scale.
    for lo,hi,s,v in CFG['colors'][color]:
        mask |= cv.inRange(hsv,(lo,s,v),(hi,255,255))
    # Do not bridge the narrow dark gap between adjacent red cubes.
    for op,k in [(cv.MORPH_OPEN,3),(cv.MORPH_CLOSE,5)]:
        if color=='red' and op==cv.MORPH_CLOSE:continue
        mask=cv.morphologyEx(mask,op,np.ones((k,k),np.uint8))
    items=[]
    for c in cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0]:
        x,y,w,h=cv.boundingRect(c)
        if x<=1 or y<=1 or x+w>=W-1 or y+h>=H-1:continue
        # At 2 px/mm, accept sides of about 16–36 mm.
        (u,v),(a,b),_=cv.minAreaRect(c)
        if min(a,b)<32 or max(a,b)>72 or cv.contourArea(c)<0.57*a*b:continue
        if visible is not None and not visible[c[:,0,1],c[:,0,0]].all():continue
        # Undo the preview scale and padding to report robot X/Y in mm.
        xy=np.array([L+(u-PAD)/2,T-(v-PAD)/2])
        if not (L-1<=xy[0]<=R+1 and B-1<=xy[1]<=T+1):continue
        items.append((xy,(x,y,w,h)))
    return sorted(items,key=lambda t:t[0][0]),mask

# Keep serial reads nonblocking so the camera and stop key stay responsive.
class Link:
    def __init__(self,port):
        import serial
        self.dev=serial.Serial(port,115200,timeout=0,write_timeout=1)
        self.buf=b''
        self.ready=self.armed=self.opened=False
        self.busy='BOOT'
        self.until=time.monotonic()+2.5
        self.note='Waiting for Mega reset'
    def send(self,cmd):
        self.busy=cmd.split()[0]
        self.until=time.monotonic()+(150 if self.busy in ('HOVER','PICK') else 25)
        self.dev.write((cmd+'\n').encode())
        self.note=cmd
        print('>',cmd,flush=True)
    def poll(self):
        self.buf+=self.dev.read(self.dev.in_waiting)
        # One read can contain partial lines or several replies.
        while b'\n' in self.buf:
            row,self.buf=self.buf.split(b'\n',1)
            row=row.decode(errors='replace').strip()
            if not row:continue
            print(row,flush=True)
            if self.busy=='BOOT':continue
            if 'READY.' in row and self.busy!='PING':raise RuntimeError('Board reset. Support arm and restart.')
            if row.startswith(('ERR','STOPPED','HOLD')):
                if self.busy!='PLAN' and not row.startswith('ERR PLAN:'):raise RuntimeError(row+'; inspect pose before restarting.')
                self.busy='';self.note=row
            elif self.busy=='PING' and row=='BLOCKPICKER 1':
                self.ready=True;self.busy='';self.note='Connected. Verify start pose before A.'
            elif self.busy=='ARM' and row=='ARMED':
                self.armed=True;self.busy='';self.note='Armed. O opens empty gripper.'
            elif self.busy=='OPEN' and row.startswith('OK OPEN'):
                self.busy='SETTLE';self.until=time.monotonic()+1
            elif row in ('PLAN OK','CYCLE DONE') and self.busy in ('PLAN','PICK','HOVER'):
                self.busy='';self.note=row
            elif self.busy and row in ('APPROACH','GRASP','TRANSFER','RELEASE','RETURN'):
                self.note=row
        if self.busy and time.monotonic()>self.until:
            if self.busy=='BOOT':self.send('PING')
            elif self.busy=='SETTLE':
                self.busy='';self.opened=True;self.note='Ready for H or P'
            else:raise RuntimeError('No completion: '+self.busy+'. Check port and sketch.')
    def close(self):
        try:
            if self.busy in ('PICK','HOVER','PLAN'):self.dev.write(b'!\n')
        finally:self.dev.close()

def glare_pixels(board):
    # Near-white clipping: diagnostic only, never a color match.
    return cv.inRange(board,(245,245,245),(255,255,255))!=0

def preview(cap,mat,args):
    color=COLORS[0]
    anchor=None
    stable=0
    message='Choose a color. Click a cube if several match.'
    clicks=[]
    def mouse(event,x,y,flags,param):
        if event==cv.EVENT_LBUTTONDOWN:clicks.append((x,y))
    cv.setMouseCallback(WIN,mouse)
    # Reject contours cut off by the physical webcam frame.
    valid=np.full(read(cap).shape[:2],255,np.uint8)
    valid[:1,:]=valid[-1:,:]=valid[:,:1]=valid[:,-1:]=0
    visible=cv.warpPerspective(valid,mat,(W,H))==255
    link=Link(args.port) if args.port else None
    try:
        while True:
            if link:link.poll()
            board=cv.warpPerspective(read(cap),mat,(W,H))
            items,mask=detect(board,color,visible)
            busy=bool(link and link.busy)
            if args.glare:
                glare=glare_pixels(board)
                board[glare]=(255,0,255)
            if busy:anchor=None;stable=0
            if clicks:
                pt=clicks[-1];clicks.clear()
                if not busy:
                    anchor=next((p for p,(x,y,w,h) in items if x<=pt[0]<x+w and y<=pt[1]<y+h),None)
                    stable=0
            # A color match near the drop point is still excluded from pickup.
            candidates=[p for p,_ in items if np.linalg.norm(p-DROP)>=55]
            if anchor is None and len(candidates)==1 and not busy:anchor=candidates[0]
            # Smooth the center while exactly one detection stays within 3 mm.
            matches=[p for p in candidates if anchor is not None and np.linalg.norm(p-anchor)<3]
            if len(matches)==1 and not busy:
                stable+=1
                anchor=.8*anchor+.2*matches[0]
            else:anchor=None;stable=0
            for xy,(x,y,w,h) in items:
                chosen=anchor is not None and np.linalg.norm(xy-anchor)<3
                cv.rectangle(board,(x,y),(x+w,y+h),(0,255,0) if chosen else (255,255,255),2)
                text(board,'%.0f,%.0f'%tuple(xy),max(15,y-4),x)
                cv.drawMarker(board,pix(xy),(255,255,255),cv.MARKER_CROSS,12,1)
            cv.circle(board,pix(DROP),110,(0,160,255),1)
            cv.drawMarker(board,pix(DROP),(0,160,255),cv.MARKER_CROSS,22,2)
            text(board,'DROP',pix(DROP)[1]-14,pix(DROP)[0]-22)
            ui=cv.copyMakeBorder(board,0,122,0,0,cv.BORDER_CONSTANT)
            text(ui,'1 Red    2 Green    3 Blue     |    '+color.upper()+'    '+str(len(items))+' found',H+20)
            text(ui,'A Arm    O Open    K Plan    H Hover    P Pick    ! Stop    Q Quit',H+43)
            text(ui,('Stable: %.1f, %.1f mm'%tuple(anchor)) if stable>=8 else 'Waiting for a stable target',H+66)
            text(ui,('Camera only' if not link else link.busy+' '+link.note)[:80],H+89)
            if args.glare:
                text(ui,'Magenta = near white. Aim lamp away from cubes. D: camera settings',H+112)
            else:text(ui,message[:80],H+112)
            cv.imshow(WIN,ui)
            if args.mask:cv.imshow('Selected mask',mask)
            key=cv.waitKey(15)&255
            if key in (27,ord('q'),ord('Q'),33) or cv.getWindowProperty(WIN,cv.WND_PROP_VISIBLE)<1:break
            if key==255 or busy:continue
            k=chr(key).lower()
            if k=='d' and args.glare and not link:
                if args.backend=='dshow':
                    cap.set(cv.CAP_PROP_SETTINGS,1)
                    print('If supported: Camera Control > Exposure. Disable Auto and lower exposure.')
                else:print('Use --backend dshow for Windows webcam controls.')
            elif k in '123':
                color=COLORS[int(k)-1];anchor=None;stable=0;message='Click the desired cube if several match.'
            elif k in 'aokhp':
                if not link or not link.ready:message='Run with --port COM6 to use the robot.';continue
                if k=='a':
                    if not link.armed:link.send('ARM '+' '.join(map(str,CFG['home_us'])))
                elif k=='o':
                    if link.armed:link.send('OPEN')
                    else:message='Verify start pose and press A first.'
                # Wait for eight stable frames before sending a target.
                elif stable<8:message='Select a stationary cube outside the drop zone.'
                elif k!='k' and not link.opened:message='Verify start pose, then A and O.'
                else:
                    cmd={'k':'PLAN','h':'HOVER','p':'PICK'}[k]
                    # Take one snapshot of the target; the Mega owns the cycle.
                    link.send(cmd+' '+' '.join(f'{v:.1f}' for v in [*anchor,*DROP]))
                    message='Wait for completion. Keep the drop location clear.'
                    anchor=None;stable=0
    finally:
        if link:link.close()

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--camera',type=int,default=CFG['camera'])
    p.add_argument('--backend',choices=['dshow','auto','msmf'],default=CFG['backend'])
    p.add_argument('--port')
    p.add_argument('--calibrate',action='store_true')
    p.add_argument('--mask',action='store_true')
    p.add_argument('--glare',action='store_true',help='Camera only: highlight near-white areas in magenta')
    args=p.parse_args()
    if args.glare and args.port:p.error('Use --glare without --port for lighting setup.')
    cap=cv.VideoCapture(args.camera,{'dshow':cv.CAP_DSHOW,'auto':cv.CAP_ANY,'msmf':cv.CAP_MSMF}[args.backend])
    try:
        for _ in range(8):img=read(cap)
        # A saved map belongs to this camera stream and reference layout.
        identity=[args.camera,args.backend,list(img.shape[:2]),MARKS.tolist()]
        cv.namedWindow(WIN,cv.WINDOW_AUTOSIZE)
        if args.calibrate:calibrate(cap,identity);return
        if not CAL.exists():raise ValueError('Run python picker.py --calibrate first.')
        saved=json.loads(CAL.read_text())
        if saved['identity']!=identity:raise ValueError('Camera or geometry changed. Recalibrate.')
        mat,err=mapping(saved['points'])
        print('Calibration check %.2f mm. Clear the drop zone before each pick.'%err)
        if args.port:print('A immediately commands C10-13:',CFG['home_us'],'Verify physical pose first!')
        preview(cap,mat,args)
    finally:
        cap.release();cv.destroyAllWindows()

if __name__=='__main__':
    try:main()
    except (ValueError,RuntimeError,OSError,cv.error) as e:sys.exit(str(e))
