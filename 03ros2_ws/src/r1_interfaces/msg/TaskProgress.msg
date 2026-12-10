# 任务完成情况（抓取/放置正确次数）
#
# 命题要求看板必须显示「所有任务码及完成情况信息」，现场用词为
# 「抓取正确次数 / 放置正确次数」。板端没有抓取/放置的感知实现，
# 因此本消息由控制端（上位机/底盘）写入，看板只负责显示。

std_msgs/Header header

uint16 grab_ok          # 抓取正确次数
uint16 place_ok         # 放置正确次数
uint16 grab_total       # 抓取目标总数（0 表示未设定）
uint16 place_total      # 放置目标总数（0 表示未设定）
string source           # 写入方标识，如 'upper' / 'chassis' / 'manual'
