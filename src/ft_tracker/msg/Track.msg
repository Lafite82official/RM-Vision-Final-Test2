# 单目标跟踪输出
std_msgs/Header header

uint32 id                  # 轨迹 ID（跨帧稳定）
bool tracking              # 本帧有观测命中=true；纯预测=false

geometry_msgs/Point position         # 滤波后的装甲板中心（米，相机系）
geometry_msgs/Vector3 velocity       # 滤波后的速度（m/s，相机系）
geometry_msgs/Point position_predict # position + velocity * T（米）

bool is_red
bool is_large_armor
