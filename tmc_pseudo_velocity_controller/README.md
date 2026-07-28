*tmc_pseudo_velocity_controller*
=============================

概要
=============================
* ジョイスティック等の逐次ユーザ入力に基づいてロボット関節を動かす際には速度制御が望ましい
* しかし、現状のロボット仕様では速度指令を受付ないため、速度指令を位置指令に変換するという擬似的な速度制御を行う

ROSインタフェース
=============================

### Publish

* *(コントローラ名)/joint_trajectory* (trajectory_msgs/msg/JointTrajectory) : ロボットへの目標軌道出力

### Subscribe

* *joint_states* (sensor_msgs/msg/JointState) : 現在関節状態
* *~ref_joint_velocity* (tmc_msgs/msg/JointVelocity) : 目標関節速度と名前

### Parameters
* *~max_velocity_joint_names* (必須) 最大速度リミットを設定する関節名
* *~max_velocity* (必須) 最大速度リミット max_velocity_joint_namesとサイズが等しく、順序が対応していること
* *~joint_trajectory_controllers* (必須) 軌道を投げるコントローラ名のリスト
* *robot_description* (必須) 関節角度リミットを読み込むために用いられるロボットモデルURDF
* *~joint_state_update_delay_from_last_command* (double: 0.05) 最終指令送信から現在角度を更新するまでの遅れ時間[s]
* *~time_from_start* (double: 0.05) 軌道開始から目標位置到達までの遷移時間[s]
