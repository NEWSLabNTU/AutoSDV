# Draws record.svg and replay.svg next to this file: one lane per device, transfers numbered as in the table below.
# python3 docs/design/assets/rig-image-pipeline/pipelines.py
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle
import os
plt.rcParams.update({'font.family':'DejaVu Sans','svg.fonttype':'path','svg.hashsalt':'rig'})
INK='#1d2530'; GPU='#2e7d32'; VID='#c25700'; RAW='#1f5fbf'; SMALL='#6b7280'
OUT=os.path.dirname(os.path.abspath(__file__))

class Fig:
    def __init__(s,W,H,title,sub):
        s.f=plt.figure(figsize=(W/100,H/100)); s.a=s.f.add_axes([0,0,1,1]); s.a.set_xlim(0,W); s.a.set_ylim(H,0); s.a.axis('off'); s.W=W
        s.t(30,34,title,24,w='bold'); s.t(30,66,sub,14,c='#4b5563')
    def t(s,x,y,x_,z=12.5,c=INK,w='normal',ha='left',va='center',**k): s.a.text(x,y,x_,fontsize=z*.72,color=c,weight=w,ha=ha,va=va,linespacing=1.35,**k)
    def lane(s,y0,y1,name,note,fill):
        s.a.add_patch(Rectangle((20,y0),s.W-40,y1-y0,fc=fill,ec='#cbd2da',lw=.8)); s.t(34,y0+24,name,15,w='bold'); s.t(34,y0+34,note,11.5,c='#4b5563',va='top')
    def box(s,x,y,w,h,head,body='',ec=INK,ls='-',fc='white'):
        s.a.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0,rounding_size=7',fc=fc,ec=ec,lw=1.5,ls=ls,zorder=3))
        if body: s.t(x+w/2,y+18,head,13,w='bold',ha='center',zorder=4); s.t(x+w/2,y+31,body,11.5,ha='center',va='top',zorder=4)
        else: s.t(x+w/2,y+h/2,head,13,w='bold',ha='center',zorder=4)
    def go(s,pts,c,n=None,at=None,ls='-',lw=2.6):
        for p,q in zip(pts[:-2],pts[1:-1]): s.a.plot([p[0],q[0]],[p[1],q[1]],color=c,lw=lw,ls=ls,solid_capstyle='round',zorder=2)
        s.a.annotate('',xy=pts[-1],xytext=pts[-2],arrowprops=dict(arrowstyle='-|>,head_width=.32,head_length=.6',color=c,lw=lw,ls=ls,shrinkA=0,shrinkB=0),zorder=2)
        if n: s.num(*at,n,c)
    def num(s,x,y,n,c):
        s.a.add_patch(Circle((x,y),12.5,fc=c,ec='white',lw=1.5,zorder=6)); s.t(x,y+.5,str(n),12.5,c='white',w='bold',ha='center',zorder=7)
    def legend(s,y,skip):
        x=30
        for c,l in[k for k in((RAW,'raw data, not compressed'),(GPU,'images in GPU memory'),(VID,'compressed video (H.265)'),(SMALL,'small data')) if k[0]!=skip]:
            s.a.plot([x,x+36],[y,y],color=c,lw=4); s.t(x+44,y,l,12.5); x+=70+len(l)*8.3
    def table(s,y,rows,cols=(30,75,430,865,1130),heads=('','From → to','What moves','How much','How it moves')):
        for x,h in zip(cols,heads): s.t(x,y,h,13,w='bold')
        s.a.plot([25,s.W-25],[y+15,y+15],color=INK,lw=1)
        for i,(n,c,*r) in enumerate(rows):
            yy=y+36+i*29; s.num(42,yy,n,c)
            for x,v in zip(cols[1:],r): s.t(x,yy,v,12.3)
            s.a.plot([25,s.W-25],[yy+14.5,yy+14.5],color='#e3e7ec',lw=.7)
        return y+36+len(rows)*29
    def save(s,n):
        s.f.savefig(f'{OUT}/{n}.svg',facecolor='white',metadata={'Date':None})

LC=dict(sens='#f4f6f8',hw='#fdf1e6',gpu='#eaf5ea',cpu='#eaf1fb',disk='#f3f0f8')

# ---------------------------------------------------------------- record
f=Fig(1800,1325,'Recording: from the cameras and the lidar to one file on the disk','scripts/rig_record.py on car C (Jetson AGX Orin). Rates measured in the 10-minute recording of 2026-12-28.')
f.lane(95,215,'Sensors','outside\nthe Jetson',LC['sens'])
f.lane(215,350,'Fixed hardware','image and video\nchips in the Jetson',LC['hw'])
f.lane(350,470,'GPU','',LC['gpu'])
f.lane(470,690,'CPU','programs',LC['cpu'])
f.lane(690,820,'Disk','NVMe SSD',LC['disk'])
f.box(215,115,330,82,'3 × ZED X Mini (FL, FR, R)','6 images of 960×600 at 60 per second\n+ motion sensor (IMU), 200 per second')
f.box(1235,115,250,82,'Robin-W lidar','10 scans per second\n72,700 points per scan')
f.box(320,245,225,82,'Image processor (ISP)','run by the camera service\n(nvargus-daemon)')
f.box(850,245,240,82,'Video encoder','H.265, 40 Mbit/s per camera\nleft + right in one picture')
f.box(625,370,205,82,'Rectify','2.5 ms per frame set;\nnot used by the recording',ls='--',ec='#7b8794')
f.box(620,490,470,78,'rigloc_zed_record','one ZED SDK recording per camera; it never\ntouches the pixels, only the finished video')
f.box(1165,490,170,78,'Lidar driver','UDP packets to\npoint clouds')
f.box(1395,490,150,78,'ros2 bag','record')
f.box(1605,490,150,78,'dumpcap','packet headers')
f.box(905,600,220,72,'rig_bag.py pack','AFTER the stop: copy,\ncompare, delete SVO2',ec=VID,fc='#fff7ef')
f.box(620,722,215,80,'3 SVO2 files','video + IMU + calibration\ndeleted after packing')
f.box(1235,722,310,80,'lidar_0.mcap: the ONE file','lidar clouds, then the cameras\' video and IMU',fc='#fffbe8')
f.box(1605,722,150,80,'.pcapng','for the clock check')
f.go([(432,197),(432,245)],RAW,1,(432,221))
f.go([(545,270),(850,270)],RAW,2,(700,270))
f.go([(590,270),(590,411),(625,411)],RAW,3,(590,345),ls=(0,(4,2)))
f.go([(970,327),(970,490)],VID,4,(970,410))
f.go([(265,197),(265,529),(620,529)],SMALL,5,(265,430))
f.go([(727,568),(727,722)],VID,6,(727,650))
f.go([(1250,197),(1250,490)],RAW,7,(1250,345))
f.go([(1335,529),(1395,529)],RAW,8,(1365,529))
f.go([(1470,568),(1470,722)],RAW,9,(1470,645))
f.go([(1440,197),(1440,300),(1680,300),(1680,490)],SMALL,10,(1680,400)); f.go([(1680,568),(1680,722)],SMALL)
f.go([(835,762),(870,762),(870,636),(905,636)],VID,11,(870,700))
f.go([(1125,636),(1330,636),(1330,722)],VID,12,(1225,636))
f.legend(850,GPU)
y=f.table(895,[
 (1,RAW,'Cameras → image processor','6 raw images','60 frame sets/s','camera cables (GMSL2) into the ZED Link Quad capture card'),
 (2,RAW,'Image processor → video encoder','unrectified images','60 frame sets/s','inside the ZED SDK; no copy to the CPU was seen'),
 (3,RAW,'Image processor → GPU','the same images','60 frame sets/s','the SDK rectifies anyway; the recording has no use for it'),
 (4,VID,'Video encoder → CPU memory','finished H.265 video','15.8 MB/s, all three','compressed; the raw images would be over 200 MB/s'),
 (5,SMALL,'Cameras → CPU','IMU samples','200 per second','through the ZED SDK, written into the SVO2 files'),
 (6,VID,'CPU → disk','video + IMU','9.45 GB in 10 min','the SDK writes the files; handed to the disk every second'),
 (7,RAW,'Lidar → CPU','raw packets','4,300 packets/s','network cable (eno1), UDP'),
 (8,RAW,'Lidar driver → ros2 bag','point clouds','23 MB/s','ROS message between two programs: copied in CPU memory'),
 (9,RAW,'CPU → disk','point clouds','14.3 GB in 10 min','written while recording, not compressed'),
 (10,SMALL,'Lidar → CPU → disk','first 72 bytes of each packet','about 0.4 MB/s','second reader on the same network port'),
 (11,VID,'Disk → CPU','the 3 SVO2 files','9.45 GB','AFTER the stop; nothing is decoded'),
 (12,VID,'CPU → disk','the same bytes, added to the bag','9.45 GB, 63 s','every byte compared before the SVO2 files are deleted')])
f.t(30,y+12,'The finished file: 23.8 GB for 10 minutes (14.3 GB lidar + 9.45 GB cameras).   The encoder\'s own memory could not be traced, so the exact route of step 2 inside the SDK is not known.',11.5,c='#4b5563')
f.save('record')

# ---------------------------------------------------------------- replay
f=Fig(1800,1225,'Replay: from the one file back to the car\'s position','scripts/rig_replay.py. Same code as live from "Image buffers" on; only the source differs. The lidar data in the file is not used.')
f.lane(95,220,'Fixed hardware','video chip\nin the Jetson',LC['hw'])
f.lane(220,375,'GPU','images stay here',LC['gpu'])
f.lane(375,610,'CPU','programs',LC['cpu'])
f.lane(610,745,'Disk','NVMe SSD',LC['disk'])
f.box(640,117,230,82,'Video decoder','H.265 to images,\n3 cameras at the same time')
f.box(640,258,230,84,'Rectify, make grey','ZED SDK')
f.box(985,258,235,84,'Image buffers','6 grey images of 960×600,\n5 buffers per camera')
f.box(1335,258,230,84,'cuVSLAM','tracks the 6 images\n8.5 ms per set (lit room)',ec=GPU)
f.a.add_patch(FancyBboxPatch((590,392),1175,204,boxstyle='round,pad=0,rounding_size=9',fc='none',ec='#1f5fbf',lw=1.3,ls=(0,(5,3)),zorder=1)); f.t(1440,580,'one program with the GPU steps above: rigloc_svo_replay',12,c='#1f5fbf',ha='right')
f.box(640,410,230,78,'ZED SDK file reader','one thread per camera')
f.box(1335,410,230,78,'Estimator','camera + IMU + wheel speed\nsmall problem, CPU only')
f.box(215,410,235,78,'rig_bag.py unpack','before the replay starts;\nunder 1 minute')
f.box(215,510,235,66,'Read wheel speed','from the bag')
f.box(215,642,235,82,'lidar_0.mcap: the ONE file','video, IMU, wheel speed,\nlidar (not used here)',fc='#fffbe8')
f.box(560,642,215,82,'3 temporary SVO2 files','same bytes as recorded;\ndeleted at the end')
f.box(1335,642,230,82,'Results','position, speed, timing\n(estimates.csv, ...)')
f.go([(300,642),(300,610),(190,610),(190,449),(215,449)],VID,1,(190,540))
f.go([(450,449),(505,449),(505,683),(560,683)],VID,2,(505,560))
f.go([(700,642),(700,488)],VID,3,(700,555))
f.go([(640,430),(600,430),(600,158),(640,158)],VID,4,(600,300))
f.go([(755,199),(755,258)],GPU,5,(755,229))
f.go([(870,300),(985,300)],GPU,6,(927,300))
f.go([(1220,300),(1335,300)],GPU,7,(1277,300))
f.go([(1450,342),(1450,410)],SMALL,8,(1450,376))
f.go([(870,449),(1335,449)],SMALL,9,(1100,449))
f.go([(390,642),(390,576)],SMALL); f.go([(450,543),(1385,543),(1385,488)],SMALL,10,(1100,543))
f.go([(1480,488),(1480,642)],SMALL,11,(1480,530))
f.legend(775,RAW)
y=f.table(820,[
 (1,VID,'Disk → CPU','video and IMU records','9.45 GB for 10 min','read from the bag; the ZED SDK can only open its own SVO2 files'),
 (2,VID,'CPU → disk','the 3 original SVO2 files','9.45 GB more, for now','written back byte for byte; this is the extra space'),
 (3,VID,'Disk → CPU','H.265 video + IMU','15.8 MB/s of recorded time','each camera\'s file is read by its own thread (since 2026-12-28)'),
 (4,VID,'CPU → video decoder','H.265 video','15.8 MB/s of recorded time','compressed data only'),
 (5,GPU,'Video decoder → GPU','decoded images','6 per frame set','inside the ZED SDK'),
 (6,GPU,'GPU → GPU','6 rectified grey images','3.5 MB per frame set','written into our buffers, inside GPU memory'),
 (7,GPU,'Buffers → cuVSLAM','a pointer, no pixels','nothing copied','cuVSLAM reads the same GPU memory'),
 (8,SMALL,'GPU → CPU','position + tracking details','pieces of 0.12 MB at most','cuVSLAM reads these back; never a whole image'),
 (9,SMALL,'File reader → estimator','IMU samples','200 per second','in CPU memory, inside the program'),
 (10,SMALL,'Bag → CPU → estimator','wheel speed','20 per second','through a small CSV file; the 2026-12-28 recording has none'),
 (11,SMALL,'CPU → disk','results','28 MB for 10 min','written at the end')])
f.t(30,y+12,'CPU and GPU share the same memory chips on a Jetson: a "transfer" crosses no cable or bus, but a copy still costs memory bandwidth. Step 8 was measured live, not in a replay; step 5 was not traced.',11.5,c='#4b5563')
f.save('replay')
