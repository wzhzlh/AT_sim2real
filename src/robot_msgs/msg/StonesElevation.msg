std_msgs/Header header      # frame_id=base_yaw_forward_left_up，行沿 x 前向、列沿 y 左向
uint32 height               # 行数 96（x 方向）
uint32 width                # 列数 64（y 方向）
float32 resolution          # 栅格边长 (m)，0.025
float32[] height_from_base  # 通道0：相对机身高度 (m)=世界高程-base.z，行优先 height*width
float32[] valid             # 通道1：有效位，1 有效 / 0 未知
float32[] confidence        # 通道2：置信度 [0,1]，未知为 0
float32[] edge_score        # 通道3：边缘分 [-1,1]，未知为 0
