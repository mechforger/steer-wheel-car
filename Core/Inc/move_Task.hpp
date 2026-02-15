#define OFFSET_ANGLE 5840 // 假设云台和底盘对齐时的偏移角度
#include <stdint.h>//TODO可以引用c头文件吗？
#ifdef __cplusplus
extern "C" {
#endif

void Init_steer_raw_ecd(uint16_t ecd0, uint16_t ecd1, uint16_t ecd2, uint16_t ecd3);
void Init_Wheel_Zero(float ang0, float ang1, float ang2, float ang3);
void move_chassis();
#ifdef __cplusplus
}
#endif