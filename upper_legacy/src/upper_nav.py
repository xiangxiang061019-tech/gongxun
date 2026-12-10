from argparse import ArgumentParser
import tkinter as tk

from nav.nav_ui import Console


def main():
    parser=ArgumentParser(description="智能搬运单路线导航台")
    parser.add_argument("--demo", action="store_true", help="离线查看与播放示例路线")
    parser.add_argument("--smoke", action="store_true", help="短时启动界面并退出，不打开串口")
    parser.add_argument("--selftest", action="store_true", help="验证规划和协议依赖")
    args=parser.parse_args()
    if args.selftest:
        from nav.nav_map import Field
        from nav.nav_mission import QR_EXAMPLE, plan_competition
        from nav.nav_wire import encode_route
        field = Field()
        mission = plan_competition(field, 2, task_code=QR_EXAMPLE)
        assert len(mission.checkpoints) == 8 and encode_route(mission.route.points, 1)
        return
    root=tk.Tk()
    app=Console(root,demo=args.demo or args.smoke)
    if args.smoke:
        root.after(1400,app._close)
    root.mainloop()
    if args.smoke and (app.result is None or len(app.checkpoints) != 8):
        raise RuntimeError("离线初赛例程未生成完整路线")


if __name__=="__main__":
    main()
