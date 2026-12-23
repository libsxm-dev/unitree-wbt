# 模型文件

G1D / H2D 遥操使用的机器人模型（URDF），来源与用途：

| 文件 | 来源 | 用途 |
|---|---|---|
| `g1/g1_body29_hand14.urdf` | xr_teleoperate `assets/g1/` | G1D 手臂连杆表（`include/manip/arm_model_data.h` 的 `kG1`：重力补偿与腕部正运动学）的生成输入 |
| `h2/H2.urdf` | xr_teleoperate_release `assets/h2/` | H2D 手臂连杆表（`include/manip/arm_model_data.h` 的 `kH2`）的生成输入；H2 关节数据表（`include/retarget/h2_model_data.h`）的生成输入 |

这些文件与参考工程中的原文件逐字节相同（xr_teleoperate / xr_teleoperate_release 为 Apache-2.0 许可）。
运行时不再解析 URDF：连杆表与关节表都在编译前由脚本生成成头文件，网格也不需要，因此没有拷贝 `meshes/` 目录。

GMR 重定向用的 G1 关节表（`include/retarget/g1_model_data.h`）来自 GMR 的机器人模型，
其手臂链的关节原点与轴和 `g1/g1_body29_hand14.urdf` 一致，关节限位在部分关节上更窄。
