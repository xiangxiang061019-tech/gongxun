"""Reference desktop navigation UI with an F429/OPS shared-port boundary.

Map drawing, mission planning, route details and JSON export are inherited
from logistics-car's PathPlannerApp. Only hardware connection and execution
controls are adapted here; no second reader opens the chassis COM port.
"""
import copy
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import ttk
from concurrent.futures import ThreadPoolExecutor
from reference_planner.gui import PathPlannerApp
from reference_planner.map_config import make_default_map
from reference_planner.mission import plan_task_route
from reference_planner.serial_protocol import Frame


from .navigation_transfer import SharedReferenceTransport


class ReferenceNavigationWindow(tk.Toplevel,PathPlannerApp):
    def __init__(self,host):
        tk.Toplevel.__init__(self,host.window)
        self.host=host;self._alive=True;self._job=None;self._send_after_plan=False
        self._planner_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='reference-planner')
        self._latest_pose=None;self._calibration_uptime=None;self._calibration_pose=None
        screen_h=self.winfo_screenheight()
        window_h=min(1030,max(720,screen_h-80))
        self.CANVAS_SIZE=min(760,max(390,window_h-305))
        PathPlannerApp.__init__(self,self,make_default_map())
        window_w=min(self.winfo_screenwidth()-60,max(1120,self.CANVAS_SIZE+480))
        self.minsize(min(1120,window_w),min(720,window_h))
        self.geometry('%dx%d+20+20'%(window_w,window_h))
        self.title('导航 · 参考工程完整规划与控制 · 300×300 OPS')
        self.transport=SharedReferenceTransport(host,self._handle_serial_frame)
        host.reference_nav_frame_cb=self.transport.receive
        self._apply_start_point(2);self.heading_var.set('0 朝右')
        self.protocol('WM_DELETE_WINDOW',self._close)
        self.after(50,self._tick)
    def _build_widgets(self):
        PathPlannerApp._build_widgets(self)
        self.board_status_var=tk.StringVar(value='控制板状态：未收到路线状态')
        ttk.Label(self.details.master,textvariable=self.board_status_var,wraplength=330).pack(
            anchor=tk.W,pady=(0,6),before=self.details)
        # Keep the reference layout while presenting the functions available
        # on this chassis commissioning port.
        for frame in self.winfo_children():
            if isinstance(frame,ttk.LabelFrame) and 'USART1' in str(frame.cget('text')):
                frame.configure(text='底盘串口与路线')
            for widget in frame.winfo_children():
                if isinstance(widget,ttk.Button) and 'TEB' in str(widget.cget('text')):widget.pack_forget()
                if isinstance(widget,ttk.Label) and '二维码由下位机相机识别' in str(widget.cget('text')):
                    widget.configure(text='本轮测试各工位导航与停车；扫码、抓取动作暂不执行')
        self.controls=ttk.LabelFrame(self,text='本车底盘测试：OPS定位，机械动作不执行',padding=5)
        self.controls.pack(side='top',fill='x',padx=8,before=self.winfo_children()[2])
        self.zone_var=tk.StringVar(value='2')
        ttk.Label(self.controls,text='启停区').pack(side='left')
        zone=ttk.Combobox(self.controls,textvariable=self.zone_var,values=('2','1'),width=3,state='readonly');zone.pack(side='left',padx=3)
        zone.bind('<<ComboboxSelected>>',lambda _:self._choose_zone())
        self.heading_var=tk.StringVar(value='0 朝右')
        ttk.Label(self.controls,text='实际车头').pack(side='left')
        ttk.Combobox(self.controls,textvariable=self.heading_var,values=('0 朝右','90 朝上','180 朝左','-90 朝下'),width=10,state='readonly').pack(side='left',padx=3)
        ttk.Button(self.controls,text='标定起点',command=self._calibrate).pack(side='left',padx=3)
        ttk.Button(self.controls,text='仅生成预览',command=self._plan_task).pack(side='left',padx=3)
        ttk.Button(self.controls,text='启动路线',command=self._start_route_on_car).pack(side='left',padx=3)
        ttk.Button(self.controls,text='停止路线',command=self._stop_route).pack(side='left',padx=3)
        ttk.Label(self.controls,text='先标定 → 预览/下发 → 确认提交 → 启动').pack(side='left',padx=8)
    def _busy(self):
        return bool(self.transport and (self.transport.active or self.transport.pending is not None) or self._job is not None)
    def _operation_error(self,message):
        self.status_var.set(message)
        self._handle_serial_log(message)
    def _calibration_heading(self,zone):
        yaw=float(self.heading_var.get().split()[0])
        expected=0 if zone==2 else 180
        if abs((yaw-expected+180)%360-180)>1:
            direction='0° 朝右' if zone==2 else '180° 朝左'
            raise RuntimeError(f'请将小车放在启停区{zone}中心，车头{direction}，并在界面选择相同朝向。')
        return yaw
    def _choose_zone(self):
        if self._busy():self.zone_var.set(str(self.start_point_id));return
        zone=int(self.zone_var.get());self._apply_start_point(zone)
        self.transport.calibrated=False;self.transport.committed_id=None
        self.heading_var.set('0 朝右' if zone==2 else '180 朝左')
        self.loaded_route_document=None;self.current_route_id=None
        self.status_var.set('已切换启停区，请把车放到对应中心并标定')
    def _calibrate(self):
        try:
            if self._busy():raise RuntimeError('请先停止运行或等待传输结束')
            self._require_transport()
            zone=int(self.zone_var.get())
            yaw=self._calibration_heading(zone)
            s=self.host.last_status or {}
            if (s.get('ops_flags',0)&3)!=3 or time.monotonic()-self.host.last_rx_time>.5:
                raise RuntimeError('请先连接底盘并等待OPS定位就绪')
            self._apply_start_point(zone)
            self.transport.calibrate(*self.start_mm,yaw,zone)
            self._calibration_uptime=s.get('uptime_ms',s.get('uptime'))
            self._calibration_pose=(s['x_mm'],s['y_mm'],s['yaw_mdeg']/1000.)
            self.current_route_id=None
            self.status_var.set('标定请求已发送，等待下位机确认')
        except (RuntimeError,OSError,ValueError) as e:self._operation_error('标定失败：'+str(e))
    def _connect_serial(self):
        if not self.host.ser or not self.host.ser.is_open:
            if hasattr(self.host,'port_var'):self.host.port_var.set(self.port_var.get())
            if hasattr(self.host,'baud_var'):self.host.baud_var.set(self.baud_var.get())
            self.host.connect()
        if self.transport.connected:
            self.status_var.set('底盘串口已连接')
        else:
            self._operation_error('底盘串口未连接，请检查端口、波特率和占用情况')
    def _disconnect_serial(self):
        if self.transport.active:self.transport.send_route_cancel(self.current_route_id or 0)
        self.host.disconnect();self.transport.invalidate()
        self.status_var.set('底盘串口已断开，请重新连接和标定')
    def _invalidate_route(self):
        if self.transport:self.transport.committed_id=None
        self.current_route_id=None;self.pending_route_id=None
        self.loaded_route_document=None
    def _stop_route(self):
        try:self._require_transport().send_route_cancel(self.transport.route_id or 0)
        except (RuntimeError,OSError) as e:self.status_var.set('停止失败：'+str(e))
    def _import_route_json(self):
        if self._busy():self.status_var.set('请先停止运行或等待传输结束');return
        self._invalidate_route()
        return PathPlannerApp._import_route_json(self)
    def _plan_task(self):
        if self._busy():self.status_var.set('请等待规划/上传完成，或停止路线后再编辑');return
        self._invalidate_route()
        plan_map=copy.deepcopy(self.plan_map)
        self.status_var.set('正在按参考工程生成任务路线和连续圆角…')
        self._job=self._planner_pool.submit(plan_task_route,plan_map,self.start_mm,None,self.goal_mm)
    def _plan_and_send_route(self):
        try:self._require_upload_ready()
        except (RuntimeError,ValueError) as e:self._operation_error('下发失败：'+str(e));return
        if self.loaded_route_document is not None:self._send_route_to_car();return
        self._send_after_plan=True;self._plan_task()
    def _require_upload_ready(self):
        transport=self._require_transport()
        if self._busy():raise RuntimeError('请等待当前操作结束')
        if not transport.calibrated:
            self._calibration_heading(int(self.zone_var.get()))
            raise RuntimeError('请先点击“标定起点”，等待控制板确认标定成功')
        return transport
    def _send_route_to_car(self):
        try:
            transport=self._require_upload_ready()
            rid=(int(time.monotonic()*1000)&0xffff) or 1
            self.route_id_var.set(str(rid));self.pending_route_id=rid
            transport.send_route(self._route_source(),route_id=rid)
            self.current_route_id=rid;self._route_upload_deadline=time.monotonic()+60
            self.status_var.set('正在下发参考路线，逐块等待确认，不自动启动')
        except (RuntimeError,ValueError,OSError,KeyError) as e:
            self.pending_route_id=None;self._operation_error('下发失败：'+str(e))
    def _handle_serial_frame(self,frame):
        if frame.message_type==0x38 and len(frame.payload)>=20 and frame.payload[16]:
            p=frame.payload
            self._latest_pose=(int.from_bytes(p[6:10],'little',signed=True),int.from_bytes(p[10:14],'little',signed=True),int.from_bytes(p[14:16],'little',signed=True)/100)
        if frame.message_type==0x38:
            if len(frame.payload)>=20 and not frame.payload[19]:
                # Keep the selected physical start until explicit recalibration.
                p=bytearray(frame.payload);p[5]=self.start_point_id or int(self.zone_var.get())
                frame=Frame(frame.message_type,bytes(p))
            self._draw_live_pose()
        PathPlannerApp._handle_serial_frame(self,frame)
        if self.transport.error and frame.message_type in (0x36,0x37):
            self._finish_route_upload(False,self.transport.error)
        if frame.message_type in (0x36,0x37) and len(frame.payload)>=4 and frame.payload[0]==0x20:
            if frame.message_type==0x36 and frame.payload[1]==0:
                self.status_var.set('起点标定成功，可以生成并下发路线')
                self._handle_serial_log('控制板已确认起点标定')
            else:
                self._operation_error('标定失败：'+(self.transport.error or '控制板未确认，请检查OPS状态'))
        if frame.message_type in (0x36,0x37) and len(frame.payload)>=4 and frame.payload[0]==0x33 and frame.payload[1]:
            self.host.route_mode=False
    def _show_route_status(self,message,payload):
        if len(payload)>=20:message+='；起点'+('已标定' if payload[19] else '未标定')
        if len(payload)>=24 and payload[20]==0xF4 and payload[21]:
            errors={5:'OPS定位失效',6:'导航运行失败',7:'用户停止',8:'运动被禁止'}
            message+='；'+errors.get(payload[21],'错误%d'%payload[21])
        self.board_status_var.set(message)
    def _draw_map(self):
        PathPlannerApp._draw_map(self)
        self._draw_live_pose()
    def _draw_live_pose(self):
        self.canvas.delete('live_pose')
        if self._latest_pose:
            x,y,yaw=self._latest_pose;px,py=self._world_to_canvas((x,y))
            self.canvas.create_oval(px-4,py-4,px+4,py+4,fill='#e7472e',tags='live_pose')
            self.canvas.create_line(px,py,px+20*math.cos(math.radians(yaw)),py-20*math.sin(math.radians(yaw)),fill='#e7472e',width=3,arrow='last',tags='live_pose')
    def _on_canvas_press(self,event):
        if self._busy():self.status_var.set('运行或传输期间不能修改地图');return
        return PathPlannerApp._on_canvas_press(self,event)
    def _on_canvas_release(self,event):
        if self._busy():return
        self._invalidate_route()
        return PathPlannerApp._on_canvas_release(self,event)
    def _clear_closures(self):
        if self._busy():return
        self._invalidate_route()
        return PathPlannerApp._clear_closures(self)
    def _send_teb_to_car(self):
        self.status_var.set('当前采用参考正式任务路线；独立TEB实验入口未启用')
    def _start_teb_on_car(self):
        self.status_var.set('请使用“启动路线”；独立TEB实验入口未启用')
    def _tick(self):
        if not self._alive:return
        if self.transport:
            self.transport.poll()
            if not self.transport.connected:
                if self.transport.calibrated or self.transport.active:self.transport.invalidate()
                self.board_status_var.set('控制板状态：串口未连接')
            s=self.host.last_status or {};uptime=s.get('uptime_ms',s.get('uptime'))
            if self.transport.calibrated and ((s.get('ops_flags',0)&3)!=3 or
                    self._calibration_uptime is not None and uptime is not None and uptime<self._calibration_uptime):
                if self.transport.connected and (self.transport.active or self.transport.pending==0x33):
                    try:self.transport.send_route_cancel(self.transport.route_id or 0)
                    except (RuntimeError,OSError):pass
                self.transport.invalidate()
                self.status_var.set('定位会话已变化，请重新摆车标定')
            if uptime is not None:self._calibration_uptime=uptime
            if self.transport.connected and time.monotonic()>=self._next_status_request:
                try:self.transport.request_route_status(self.current_route_id or 0)
                except (RuntimeError,OSError) as e:
                    self.transport.invalidate();self.status_var.set('串口状态查询失败：'+str(e))
                self._next_status_request=time.monotonic()+.3
        if self._job is not None and self._job.done():
            try:
                result=self._job.result();self.last_result=self.last_task_result=result
                self.loaded_route_document=None
                self.details.configure(state='normal');self.details.delete('1.0','end')
                self.details.insert('end',result.reason.split('；',1)[0]+'\n各执行点：阶段 / 坐标mm / 航向 / 标志\n\n')
                self._handle_serial_log(result.reason)
                for i,p in enumerate(result.execution_waypoints):
                    self.details.insert('end','%02d %s (%g,%g) %.0f° %s\n'%(i+1,p.stage,*p.point_mm,p.yaw_deg,','.join(p.flags)))
                self.details.configure(state='disabled');self._draw_map()
                self.status_var.set('参考任务路线已生成：%d个执行点'%len(result.execution_waypoints) if result.success else result.reason)
                self._job=None
                if result.success and self._send_after_plan:self._send_route_to_car()
            except Exception as e:self.status_var.set('规划失败：'+str(e));self._job=None
            self._send_after_plan=False
        self.after(50,self._tick)
    def _close(self):
        if self.transport and (self.transport.active or self.transport.pending is not None):
            try:self.transport.send_route_cancel(self.transport.route_id or 0)
            except (RuntimeError,OSError):pass
        self._alive=False;self._planner_pool.shutdown(wait=False,cancel_futures=True)
        self.host.reference_nav_frame_cb=None;self.destroy()
