"""Exercise the real reference Tk window without connecting a COM port."""
from pathlib import Path
import argparse,json,sys,time,tkinter as tk
from types import SimpleNamespace
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from navigation.navigation_window import ReferenceNavigationWindow
from rk.rk_serial import RkSerial
parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);parser.add_argument('--visible',action='store_true');args=parser.parse_args()
root=tk.Tk();root.withdraw()
host=SimpleNamespace(window=root,rk=RkSerial(),ser=None,last_status={},last_rx_time=0,route_mode=False,zero_all=lambda:None)
win=ReferenceNavigationWindow(host)
if not args.visible:win.geometry("+20000+20000")
win._plan_task()
deadline=time.monotonic()+50
while win._job is not None and time.monotonic()<deadline:
    root.update()
    time.sleep(.02)
assert win._job is None and win.last_task_result.success,win.status_var.get()
assert len(win.last_task_result.execution_waypoints)==49
win._latest_pose=(150,150,0);win._draw_live_pose();root.update()
assert len(win.canvas.find_withtag('live_pose'))==2
assert win.canvas.winfo_height()>=win.CANVAS_SIZE,(win.canvas.winfo_height(),win.CANVAS_SIZE)
assert win.transport.connected is False
assert win.start_mm==(150.,150.)
report={'passed':True,'canvas_items':len(win.canvas.find_all()),'execution_points':len(win.last_task_result.execution_waypoints),
        'title':win.title(),'screen':[win.winfo_screenwidth(),win.winfo_screenheight()],
        'window':[win.winfo_width(),win.winfo_height()],'no_serial_opened':True}
Path(args.output).write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=True),flush=True)
if args.visible:
    win.title('导航离线验收 · 参考工程完整规划与控制')
    win.after(180000,win._close)
    win.bind('<Destroy>',lambda event:root.quit() if event.widget is win else None)
    root.mainloop()
    root.destroy()
else:
    win._close();root.destroy()
