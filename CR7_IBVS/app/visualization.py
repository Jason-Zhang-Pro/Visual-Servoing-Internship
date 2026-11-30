"""Read-only QR detection window. Does not command robot motion."""
import json
import math
from pathlib import Path
import time
import msvcrt
import tkinter as tk
from tkinter import ttk

from .connection import connect
from .qr_detection import detect_corners
from .camera import CAMERA_PATH
from .config import ROOT,LOGS,SETTINGS
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont,ImageTk


class DetectionWindow:
    def __init__(self):
        self.window=tk.Tk()
        self.window.title('CR7 二维码实时检测 — 仅观察，不控制机械臂')
        self.window.geometry('820x890')
        self.window.configure(bg='#111827')
        self.picture=tk.Label(self.window,bg='#111827')
        self.picture.pack(fill='both',expand=True)
        self.status=tk.StringVar(value='正在连接 CoppeliaSim…')
        ttk.Label(self.window,textvariable=self.status,wraplength=790).pack(fill='x',padx=10,pady=5)
        bar=ttk.Frame(self.window);bar.pack(fill='x',padx=10,pady=5)
        ttk.Button(bar,text='保存当前检测截图',command=self.snapshot).pack(side='left')
        ttk.Button(bar,text='停止动态跟踪',command=self.stop_dynamic).pack(side='left',padx=8)
        ttk.Button(bar,text='关闭检测窗口',command=self.window.destroy).pack(side='right')
        self.sim=None;self.detector=cv2.QRCodeDetector();self.frame=None
        self.last_saved=0;self.limits_text='';self.last_joints=0
        font_path=Path('C:/Windows/Fonts/msyh.ttc')
        self.font=ImageFont.truetype(str(font_path),23) if font_path.exists() else ImageFont.load_default()
        self.small=ImageFont.truetype(str(font_path),19) if font_path.exists() else self.font
        self.out=LOGS/'detection';self.out.mkdir(parents=True,exist_ok=True)
        self.last_focus_request=0
        self.window.after(100,self.tick)
        self.window.after(100,self.poll_focus)

    def poll_focus(self):
        try:
            request=(self.out/'show_request.txt').stat().st_mtime_ns
            if request>self.last_focus_request:
                self.last_focus_request=request
                self.window.deiconify();self.window.lift()
                self.window.attributes('-topmost',True)
                self.window.after(600,lambda:self.window.attributes('-topmost',False))
        except OSError:pass
        self.window.after(200,self.poll_focus)

    def snapshot(self):
        if self.frame is not None:
            name=time.strftime('detection_%Y%m%d_%H%M%S.png')
            self.frame.save(self.out/name)
            self.status.set(f'截图已保存：{self.out/name}')

    def stop_dynamic(self):
        (LOGS/'dynamic_stop.request').write_text(str(time.time()),encoding='utf-8')
        self.status.set('已请求停止动态跟踪，等待控制器安全停止。')

    def tick(self):
        try:
            if self.sim is None:
                self.client,self.sim,base,self.joints=connect()
                import zmq
                self.client.socket.setsockopt(zmq.RCVTIMEO,2000)
                self.camera=self.sim.getObject(CAMERA_PATH)
                self.target=self.sim.getObject('/QR_Target')
            sim=self.sim
            sim.handleVisionSensor(self.camera)
            buf,res=sim.getVisionSensorImg(self.camera)
            rgb=np.flipud(np.frombuffer(buf,np.uint8).reshape(res[1],res[0],3)).copy()
            bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
            found,points=detect_corners(self.detector,bgr)
            width,height=res;center=np.array([(width-1)/2,(height-1)/2])
            angle=sim.getObjectFloatParam(self.camera,sim.visionfloatparam_perspective_angle)
            focal=width/(2*math.tan(angle/2))
            target_width=sim.getObjectFloatParam(self.target,sim.objfloatparam_objbbox_max_x)-sim.getObjectFloatParam(self.target,sim.objfloatparam_objbbox_min_x)
            state={}
            try:state=json.loads((LOGS/'ibvs/live_status.json').read_text(encoding='utf-8'))
            except (OSError,ValueError):pass
            if not state:
                try:
                    last=json.loads((LOGS/'ibvs/last_error.json').read_text(encoding='utf-8'))
                    state={'state':'LAST_ERROR','error':last.get('error','')}
                except (OSError,ValueError):pass
            depth_goal=state.get('desired_depth_m',SETTINGS['controller']['desired_depth_m'])
            half=focal*(target_width*25/33)/depth_goal/2
            goal=np.array([center+[-half,-half],center+[half,-half],center+[half,half],center+[-half,half]])
            cv2.polylines(bgr,[goal.astype(np.int32)],True,(50,210,50),2)
            cv2.drawMarker(bgr,tuple(center.astype(int)),(255,200,0),cv2.MARKER_CROSS,32,2)
            lines=['绿色：期望框    橙色：检测四角    蓝色十字：图像中心']
            metadata={'detected':bool(found),'control_state':state}
            if found and points is not None:
                p=points.reshape(4,2);pc=p.mean(axis=0)
                cv2.polylines(bgr,[p.astype(np.int32)],True,(0,140,255),3)
                for i,(a,b) in enumerate(zip(p,goal)):
                    cv2.circle(bgr,tuple(a.astype(int)),6,(0,255,255),-1)
                    cv2.line(bgr,tuple(a.astype(int)),tuple(b.astype(int)),(220,150,80),1)
                    cv2.putText(bgr,['TL','TR','BR','BL'][i],tuple((a+[7,-8]).astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,200,255),2)
                cv2.line(bgr,tuple(center.astype(int)),tuple(pc.astype(int)),(255,200,0),2)
                offset=pc-center;err=float(np.linalg.norm(offset))
                edge=p[1]-p[0];yaw=math.degrees(math.atan2(edge[1],edge[0]))
                rms=float(np.sqrt(np.mean((p-goal)**2)))
                lines+=['检测成功',f'中心偏差 {err:.2f} px    水平 {offset[0]:+.2f}    垂直 {offset[1]:+.2f}',f'朝向偏差 {yaw:+.2f}°    四角 RMS {rms:.2f} px']
                metadata.update(center_error_px=err,angle_deg=yaw,rms_px=rms,corners=p.tolist())
            else:
                lines+=['检测丢失：二维码可能出视野、被遮挡或太小']
            m=np.array(sim.getObjectMatrix(self.camera,sim.handle_world)).reshape(3,4)
            tp=np.array(sim.getObjectPosition(self.target,sim.handle_world))
            depth=float((m[:,:3].T@(tp-m[:,3]))[2])
            lines.append(f'相机世界 Z {m[2,3]:.4f} m    目标深度 {depth:.4f} m')
            if time.monotonic()-self.last_joints>1:
                margins=[]
                for i,h in enumerate(self.joints):
                    q=sim.getJointPosition(h);_,interval=sim.getJointInterval(h)
                    margin=min(q-interval[0],interval[0]+interval[1]-q)
                    margins.append((margin,i+1))
                margin,joint=min(margins)
                self.limits_text=f'最近限位：第 {joint} 轴，剩余 {math.degrees(margin):.2f}°'
                self.last_joints=time.monotonic()
            lines.append(self.limits_text)
            label={'STARTING':'准备中','RUNNING':'闭环运行中','CONVERGED':'已收敛','ERROR':'错误停止','LAST_ERROR':'上次发生错误（历史记录）','TRACKING':'动态追踪中','HOLD':'已对齐，持续观察','LOST':'目标丢失，保持不动','LIMIT':'关节限位，保持观察','STOPPED':'动态跟踪已停止'}.get(state.get('state'),'未启动控制器')
            running=sim.getSimulationState()!=sim.simulation_stopped
            lines.append(('仿真：运行中' if running else '仿真：已停止')+'    最近控制记录：'+label)
            if state.get('error'):lines.append(state['error'])
            camera_image=Image.fromarray(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB))
            panel_height=34*len(lines)+20
            picture=Image.new('RGB',(width,height+panel_height),'#111827')
            picture.paste(camera_image,(0,0))
            draw=ImageDraw.Draw(picture)
            for i,line in enumerate(lines):draw.text((15,height+10+i*34),line,font=self.font,fill='#f8fafc')
            self.frame=picture
            preview=picture.copy();preview.thumbnail((800,800))
            self.photo=ImageTk.PhotoImage(preview);self.picture.configure(image=self.photo)
            self.status.set('此窗口只观察检测结果；关闭窗口不会停止控制程序。')
            if time.monotonic()-self.last_saved>1:
                picture.save(self.out/'live.png')
                (self.out/'live.json').write_text(json.dumps(metadata,indent=2),encoding='utf-8')
                self.last_saved=time.monotonic()
        except Exception as exc:
            self.status.set(f'暂未获得相机图像：{exc}。请打开含 D455_RGB 的场景，并关闭阻塞弹窗。')
            self.sim=None
        self.window.after(round(1000/SETTINGS['camera']['fps']),self.tick)


def main():
    folder=LOGS/'detection';folder.mkdir(parents=True,exist_ok=True)
    # The OS releases this lock even if the viewer crashes.
    instance_lock=(folder/'viewer.lock').open('a+b')
    instance_lock.seek(0,2)
    if instance_lock.tell()==0:instance_lock.write(b'0');instance_lock.flush()
    instance_lock.seek(0)
    try:
        msvcrt.locking(instance_lock.fileno(),msvcrt.LK_NBLCK,1)
    except OSError:
        (folder/'show_request.txt').write_text(str(time.time_ns()),encoding='utf-8')
        raise SystemExit(0)
    (folder/'show_request.txt').write_text(str(time.time_ns()),encoding='utf-8')
    viewer=DetectionWindow();viewer.window.mainloop()
