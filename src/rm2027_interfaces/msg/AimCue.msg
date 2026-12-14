# 高频水平粗指向预瞄流（无回执、只认最新帧，不传俯仰角）
uint64 request_id
bool valid
# 绝对目标偏航角（rad，[-pi, pi]，零点为己方朝向对方 +X，左正右负）
float64 target_yaw
