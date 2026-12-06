# 一帧图像的全部检测结果；header 与输入图像一致，供下游做时间对齐。
std_msgs/Header header

uint32 image_width
uint32 image_height

Detection2D[] detections
