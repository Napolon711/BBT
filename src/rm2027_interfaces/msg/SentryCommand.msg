# 哨兵自主决策指令（上行，4 字段）
# 桥收到本消息后把 4 个字段分别打包为串口话题下发：
#   buy_bullet_num          → sentry_buy_bullet_num (uint16)
#   remote_buy_bullet_times → sentry_remote_buy_bullet_times (uint16)
#   remote_buy_hp_times     → sentry_remote_buy_hp_times (uint16)
#   state                   → sentry_state (uint8)
# 下位机负责裁判协议组帧；上位机只提供以下具名业务字段
#
# ★ 计数为绝对值：非远程兑换发弹量累计值只能单调递增；
#   远程兑换次数以桥回读为基准，每次加1，不按电控内部编码截断或回绕。
#   A 根据 sentry_info 回读生成目标；裁判服务器判断实际兑换资格。
# ★ 阵亡确认复活由下位机自动完成，不经本消息
uint16 buy_bullet_num           # 非远程兑换发弹量累计值（要考虑操作手）
uint16 remote_buy_bullet_times   # 远程兑换弹量累计请求次数（每次加1，要考虑操作手）
uint16 remote_buy_hp_times       # 远程兑换血量累计请求次数（每次加1，要考虑操作手）
uint8 state                     # 姿态 1..6：1 进攻/2 防御/3 移动/4 强化进攻/5 强化防御/6 强化移动
                                # （默认 3；下位机需支持完整 1..6 姿态值）
                                # 操作手可在选手端切姿态（指挥手命令 7..12），自动哨兵每次干预另收 50 金币（规则 §5.7.2）
