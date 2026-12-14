# 决策给 A 的一次业务请求；request_id 在调用方生命周期内唯一，切换模型不重置。
# 重发同一 request_id 不创建第二笔交易。每条意图只指定一种 operation。
# REMOTE_AMMO / LOCAL_AMMO 共用 ammo FIFO，仍由 operation 区分实际动作。
uint8 REMOTE_AMMO=1
uint8 LOCAL_AMMO=2
uint8 REMOTE_HP=3
uint8 POSTURE=4

uint8 ATTACK=1
uint8 DEFENCE=2
uint8 MOVE=3

uint64 request_id
uint8 operation
uint16 ammo_amount     # 仅 LOCAL_AMMO：本次增量，单位发，正数且为10的整数倍
uint8 posture          # 仅 POSTURE：ATTACK / DEFENCE / MOVE
bool strengthened     # 仅 POSTURE：是否强化
