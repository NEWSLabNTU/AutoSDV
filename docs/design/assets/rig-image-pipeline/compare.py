# Draws compare.svg (what `just rig compare` runs), compare-settings.svg (its settings) and compare-replay.svg
# (`just rig replay`) next to this file.
# python3 docs/design/assets/rig-image-pipeline/compare.py
import os, matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
plt.rcParams.update({'svg.fonttype':'path','svg.hashsalt':'rig'})
OUT=os.path.dirname(os.path.abspath(__file__))
G,R,B,K='#1c8a3a','#cc2a24','#2b5fc4','#444444'
f,a=plt.subplots(figsize=(17,9.6)); a.set_xlim(0,170); a.set_ylim(0,96); a.axis('off')
def box(x,y,w,h,t,s='',fc='white',ec=K,lw=1.4):
    a.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0,rounding_size=1',fc=fc,ec=ec,lw=lw,zorder=3))
    a.text(x+w/2,y+h/2+(1.9*(s.count('\n')+1)/2 if s else 0),t,ha='center',va='center',fontsize=13,weight='bold',zorder=4)
    if s: a.text(x+w/2,y+h/2-1.6,s,ha='center',va='center',fontsize=10.5,zorder=4)
def arr(p,t='',at=None,c=K,lw=1.6,ls='-',ha='center'):
    if len(p)>2: a.plot(*zip(*p[:-1]),c=c,lw=lw,ls=ls,zorder=2,solid_capstyle='butt')
    a.annotate('',p[-1],p[-2],arrowprops=dict(arrowstyle='-|>',color=c,lw=lw,ls=ls,shrinkA=0,shrinkB=0,mutation_scale=16),zorder=2)
    if t: a.text(*at,t,ha=ha,va='center',fontsize=10.5,color=c,zorder=5)
a.text(85,93,'just rig compare: what runs live on the car',ha='center',fontsize=19,weight='bold')
a.text(85,89.3,'You drive by remote. Planning, control and the actuator are off.',ha='center',fontsize=12,color=K)
a.add_patch(FancyBboxPatch((66,8),70,45,boxstyle='round,pad=0,rounding_size=1',fc='#f6f6f6',ec='#bbbbbb',zorder=0)); a.text(68,50.3,'Autoware localization',fontsize=12,color=K,va='center')
box(2,68,25,13,'3 ZED X Mini','HD1080, 60 fps')
box(2,39,25,10,'Wheel speed','20 Hz')
box(2,12,25,11,'Robin-W lidar','10 Hz')
box(70,66,34,17,'Camera tracker','rigloc_localizer: cuVSLAM, GPU\nmedian 6.5 ms per image set',fc='#dcf5e1',ec=G,lw=2.4)
box(70,36,26,11,'gyro_odometer','wheel speed + gyro')
box(110,36,23,11,'EKF','50 Hz')
box(40,12,18,11,'Lidar filters')
box(70,12,26,11,'CUDA NDT','scan to map, GPU, 10 Hz',fc='#ffdfdc',ec=R,lw=2.4)
box(110,12,23,11,'pose_initializer','refused while moving')
box(66,0.5,34,5.5,'Point cloud map')
box(142,66,26,17,'rig_viz','aligns the paths over\nthe first 8 m,\nthen shows the gap')
box(142,30,26,20,'RViz','green: tracker, red: NDT\nmap, camera pictures,\ngap text',fc='#dfe9ff',ec=B,lw=2.4)
arr([(27,74.5),(70,74.5)],'images + the rear camera\'s IMU',(48.5,76.3))
arr([(27,45),(48,45),(48,69),(70,69)],'wheel speed',(49,58),ha='left')
arr([(27,41),(70,41)],'wheel speed',(56,42.7))
arr([(83,66),(83,47)],'rear gyro, 200 Hz,\nbias removed',(84.5,58.5),ha='left')
arr([(27,17.5),(40,17.5)]); arr([(58,17.5),(70,17.5)])
arr([(96,41.5),(110,41.5)],'motion',(103,43.2))
arr([(83,6),(83,12)])
arr([(91,23),(91,31),(114,31),(114,36)],'NDT pose',(103,32.6))
arr([(119,36),(119,27.5),(78,27.5),(78,23)],'first guess for the next scan',(105,25.8))
arr([(110,17.5),(96,17.5)],'start pose',(103,19.2))
arr([(129,23),(129,36)])
arr([(104,74.5),(142,74.5)],'tracker pose',(123,76.3),c=G,lw=3)
arr([(94,12),(94,9.8),(138.5,9.8),(138.5,69),(142,69)],'NDT pose',(137.6,61),c=R,lw=3,ha='right')
arr([(155,66),(155,50)],'both paths',(156,58),ha='left',lw=2)
arr([(147,30),(147,17.5),(133,17.5)],'your "2D Pose\nEstimate" click',(148.2,23),c=B,ls='--',ha='left')
arr([(100,3.2),(166,3.2),(166,30)],'map to display',(150,4.9))
f.savefig(os.path.join(OUT,'compare.svg'),bbox_inches='tight',metadata={'Date':None})

# ---- the settings
f,a=plt.subplots(figsize=(17,11.6)); a.set_xlim(0,170); a.set_ylim(0,119); a.axis('off')
a.text(85,117,'just rig compare: the settings, and where to change them',ha='center',fontsize=19,weight='bold')
a.text(85,113,'bold: what it is now',ha='center',fontsize=12,color=K)
def panel(y,h,c,fc,head,how,when,rows):
    a.add_patch(FancyBboxPatch((1,y),168,h,boxstyle='round,pad=0,rounding_size=1',fc=fc,ec=c,lw=2,zorder=0))
    a.text(4,y+h-3.2,head,fontsize=14.5,weight='bold',color=c,va='center'); a.text(4,y+h-7,how,fontsize=11,va='top',linespacing=1.5); a.text(4,y+2.6,when,fontsize=11,weight='bold',color=c,va='center')
    for i,(n,now,what) in enumerate(rows):
        yy=y+h-3.4-i*4.1
        a.text(58,yy,n,fontsize=11.5,family='DejaVu Sans Mono',va='center'); a.text(88,yy,now,fontsize=11.5,weight='bold',va='center'); a.text(112,yy,what,fontsize=11,va='center')
panel(79.5,31,B,'#eef3ff','1  Command line','just rig compare  name:=value ...\n\nvehicle_id, map_path, rig_params and\nruns_dir have defaults in rig.local.env','for this run only',[
 ('map_path:=','the corridor map','the folder with the map'),
 ('rig_params:=','the HD1080 file','the camera file (box 2)'),
 ('images_hz:=','2.0','camera pictures per second in RViz; 0 = none'),
 ('out_dir:=','new dated folder','logs and paths; in runs_dir (rig.local.env)'),
 ('record:=','true','false: no video or raw lidar, so no just rig replay'),
 ('cuda_ndt_param_file:=','indoor preset','another NDT file; the scan filters\' files: box 3'),
 ('lidar_model:=','robin-w','vlp16, vlp32c or cube1 on another car')])
panel(44,32.5,G,'#ebf8ee','2  Camera file','edit the file rig_params names, or copy it\nand give the copy with rig_params:=','from the next start',[
 ('zed_resolution:','HD1080','SVGA is lighter; HD1200 is not tried yet'),
 ('zed_fps:','60','30 needs config_file with "every": 3 (60 has 6)'),
 ('multicam:','performance','precision: slower, uses more cameras fully'),
 ('image_scale:','1.0','0.5 = track at half size, faster'),
 ('imu_camera:','R','or FR; never FL, its gyro is bad'),
 ('wheel.scale:','0.0 = none','corrects the wheel speed, e.g. 1.02'),
 ('layout, zed_serials, rig_yaml','','the cameras and their mounting: leave')])
panel(18,23,R,'#fff0ee','3  NDT files','autosdv_launch/config/localization/indoor/\ncopy a file and give the copy on the\ncommand line: every car with the indoor\npreset uses this folder','from the next start',[
 ('resolution:','2.0 m','map cells; for 1.0 take ndt_scan_matcher.param.yaml'),
 ('max_iterations:','30','most steps per scan'),
 ('voxel_size_x, y, z:','0.2 m','scan thinning  (ndt_voxel_grid_param_file:=)'),
 ('sample_num:','3000 points','kept per scan  (ndt_random_downsample_param_file:=)')])
panel(1,14,K,'#f5f5f5','4  RViz','Panels > Add New Panel > Displays','at once; lost when RViz closes',[
 ('Point cloud map','on','tick, Alpha (0.7), Size (2 pixels)'),
 ('Rig path, NDT path','green, red','tick, colour, line width'),
 ('Cameras','on','tick; for less load use images_hz:=0')])
f.savefig(os.path.join(OUT,'compare-settings.svg'),bbox_inches='tight',metadata={'Date':None})

# ---- record and replay
f,a=plt.subplots(figsize=(17,8)); a.set_xlim(0,170); a.set_ylim(0,80); a.axis('off')
a.text(85,77,'Record a drive once, replay it after every change',ha='center',fontsize=19,weight='bold')
for x,w,c,fc,t in ((1,38,B,'#eef3ff','just rig compare'),(47,26,K,'#f5f5f5','RUN_DIR'),(81,88,G,'#f2faf4','just rig replay')):
    a.add_patch(FancyBboxPatch((x,8),w,64,boxstyle='round,pad=0,rounding_size=1',fc=fc,ec=c,lw=2,zorder=0)); a.text(x+w/2,68.5,t,ha='center',va='center',fontsize=11.5,weight='bold',color=c)
box(5,50,30,12,'3 ZED X Mini'); box(5,31,30,13,'Robin-W lidar,','wheel speed, rear IMU,\nyour start pose'); box(5,13,30,12,'Both live paths','tracker and NDT')
box(50,50,20,12,'cameras/','H.265 video'); box(50,31,20,13,'lidar/','ROS bag, raw data'); box(50,13,20,12,'lidar/','ROS bag, results')
box(86,50,30,12,'1  Camera tracker','your changed code or settings',fc='#dcf5e1',ec=G,lw=2.4); box(86,31,30,13,'2  CUDA NDT + EKF','your changed code or settings',fc='#ffdfdc',ec=R,lw=2.4)
box(86,13,30,12,'3  Comparison','this replay against the drive')
box(133,38,31,18,'RViz','both new paths,\nat the drive\'s speed',fc='#dfe9ff',ec=B,lw=2.4); box(133,13,31,12,'replays/DATE','paths.png, summary.txt')
for y in (56,37.5,19): arr([(35,y),(50,y)]); arr([(70,y),(86,y)])
arr([(116,56),(123,56),(123,50),(133,50)],c=G,lw=3); arr([(116,37.5),(123,37.5),(123,43),(133,43)],c=R,lw=3)
arr([(119.5,56),(119.5,21.5),(116,21.5)],c=G); arr([(101,31),(101,25)],c=R); arr([(116,17),(133,17)])
arr([(70,22),(76,22),(76,33.5),(86,33.5)],c=K,ls='--'); a.text(77,28,'NDT\'s start\nposition, once',ha='left',va='center',fontsize=10.5,color=K)
a.text(85,3.5,'together:=true: steps 1 and 2 run at the same time, with the cameras\' pictures.   Changed NDT only? tracker:=live skips step 1.',ha='center',fontsize=12.5,color=K)
f.savefig(os.path.join(OUT,'compare-replay.svg'),bbox_inches='tight',metadata={'Date':None})
