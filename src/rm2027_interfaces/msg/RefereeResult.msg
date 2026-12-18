# A 的请求终态。FAILED 表示参数不可表达或首次发送后1.1s内未观察到目标达成。
# SUCCEEDED 只表示回读目标达成，不证明购买来源，不等待实际HP或弹量增加。
uint8 SUCCEEDED=1
uint8 FAILED=2

uint64 request_id
uint8 operation
uint8 status
uint16 target_value       # 非远程累计弹量 / 远程次数 / 基础姿态，由 operation 区分
uint16 observed_value
bool target_strengthened
bool observed_strengthened
