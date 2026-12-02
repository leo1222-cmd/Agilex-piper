# 修改各ID对应参数配置（JSON文件）具体步骤——ID0作为示例
改某个 ID 的夹取位置或放回位置，不用改总控代码，只需要重新示教对应 ID 的 pose，覆盖 JSON 里的记录就行。主要需示教：
- 夹取位置：`pose_name`
- 放回位置：`return_pose_name`

## 1、修改某个 ID 对应夹取位置
比如修改ID0：
```bash
cd ~/piper
source ~/venvs/piper_dual/bin/activate

python teach_grasp_full_pose.py \
  --id 0 \
  --slave-can can1
```
具体流程：
```
主从把从臂移动到新的 ID0 夹取位
↓
确认夹爪与试剂位置正确
↓
保存
↓
覆盖 teach_reagent_grasp_pose_id0
↓
task_targets.json 仍保持：
pose_name = teach_reagent_grasp_pose_id0
```
按流程走完，就会自动读取新的 ID0 夹取位置。

## 2、修改某个 ID 对应的放回位置
比如修改ID0：
```bash
cd ~/piper
source ~/venvs/piper_dual/bin/activate

python teach_return_full_pose.py \
  --id 0 \
  --slave-can can1
```

具体流程：
```
用主从移动到新的放回预位
↓
试剂对准对应孔
↓
下端距离孔口约 10 mm
↓
按 Enter
↓
检查姿态
↓
输入 SAVE
```
因为脚本默认 pose 名是：
```
teach_reagent_return_pose_id0
```
所以重新 SAVE 后会直接覆盖 ID0 原来的放回位置，不需要再改总控。

## 3、修改固定安全位
运动机械臂到安全位，执行以下命令保存：
```bash
cd ~/piper

source ~/venvs/piper_dual/bin/activate

python teach_safe_pose.py
```
按提示流程操作即可

## 4、夹取与拔出流程相关参数说明与修改

具体修改task_targets.json文件，相关参数说明如下：

```bash
拔出参数：pull

distance_mm ：垂直向上拔出距离

speed ：MOVE_L 拔出速度

final_z_tol_mm ：最终拔出高度误差允许值

max_xy_drift_mm ：拔出后 XY 漂移允许值

max_rpy_drift_deg ：拔出后姿态误差允许值


自动放回参数：return

insert_mm ：垂直向下插入距离

insert_speed ：MOVE_L 垂直插入速度

retract_speed ：松开夹爪后的 MOVE_L 反向上撤速度

approach_speed ：移动至插入准备位的 MOVE_J 速度


夹爪参数：

open_mm ：夹爪打开目标位置

close_mm ：夹爪闭合目标位置

gripper_effort ：夹爪控制力度参数

close_wait_s ：闭合后等待时间
```
