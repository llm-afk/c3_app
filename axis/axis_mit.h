#ifndef AXIS_MIT_H
#define AXIS_MIT_H

#ifdef __cplusplus
extern "C" {
#endif

/* 所有量均以关节输出端为参考，指令和反馈采用相同的位置零点和正方向。 */
typedef struct {
    float torque_limit_nm;   // 双向目标力矩幅值上限 (N·m)
} axis_mit_cfg_t;

typedef struct {
    float position_rad;      // 目标位置 (rad)
    float speed_rad_s;       // 目标速度 (rad/s)
    float kp;                // 刚度 (N·m/rad)
    float kd;                // 阻尼 (N·m·s/rad)
    float torque_nm;         // 前馈力矩 (N·m)
} axis_mit_cmd_t;

typedef struct {
    float position_rad;      // 连续关节位置 (rad)
    float speed_rad_s;       // 关节速度 (rad/s)
} axis_mit_fb_t;

typedef struct {
    float torque_nm;         // 限幅后的目标力矩 (N·m)，由 axis 转换为电流指令
} axis_mit_output_t;

/* 停机时配置，每拍由 axis 写入指令和反馈。主动阻尼时指令仅 kd 非零。 */
extern axis_mit_cfg_t axis_mit_cfg;
extern axis_mit_cmd_t axis_mit_cmd;
extern axis_mit_fb_t axis_mit_fb;
extern axis_mit_output_t axis_mit_output;

/* 初始化时清零输出，每拍计算关节力矩。 */
void axis_mit_init(void);
void axis_mit_loop(void);

#ifdef __cplusplus
}
#endif

#endif
