#开始录制reward
ros2 run rokae_arm rokae_arm_driver_node_ar5

ros2 run bridge bridge_node

ros2 run driver effector_node

ros2 run sampler_py rs_camera_node

source /home/zj/rokae_single/scripts/ros_setup.sh

ros2 run system system_node_vr \
  --ros-args \
  -p remote_plan_type:=rl_cart


#预训练BC
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples
source ../env_hilserl.sh

mapfile -t DEMOS < <(ls /home/zj/rokae_single/src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/rokae_grasp_*_30hz_*_shard*.pkl | sort)
DEMO_ARGS=()
for p in "${DEMOS[@]}"; do
  DEMO_ARGS+=(--demo_path="$p")
done

CUDA_VISIBLE_DEVICES=0 TF_ENABLE_ONEDNN_OPTS=0 python train_bc.py \
  --exp_name=rokae_grasp \
  "${DEMO_ARGS[@]}" \
  --bc_checkpoint_path=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/bc_ckpt_cartesian_xyz_delta_30hz_roi \
  --train_steps=20000

######################数据，

#打标签，确认成功关键帧，以及crop，他们的json
python3 /home/zj/rokae_single/src/reinforcement_learning/rl_mark.py  /home/zj/rokae_single/record_data/2026-08-17

#根据json生成新的RL数据
conda activate hilserl

python /home/zj/rokae_single/src/reinforcement_learning/rl_data_reward_classifer.py \
  /home/zj/rokae_single/record_data/2026-08-17 \
  --reward-action action1

#replay rl data
python3 /home/zj/rokae_single/src/reinforcement_learning/replay_rl.py \
 /home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_16-39-20/demo/16_18_59_demo.pkl \
  --execute \
  --confirm-motion


#训练reward classifer
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion

export ROKAE_RL_CROP_CONFIG=/home/zj/rokae_single/record_data/2026-08-17/rl_crop.json

python /home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/train_reward_classifier.py \
  --exp_name=rokae_grasp \
  --data_dir=/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_16-39-20/reward_classifier/grasp \
  --checkpoint_dir=/home/zj/rokae_single/src/reinforcement_learning/checkpoint/reward_classifier/reward_classifier_08_17_grasp

#验证reward classifer(可以略过)
#/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/eval_reward_classifier.py
#下面

source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/rokae_single/src/reinforcement_learning/hil-serl/env_hilserl.sh

export ROKAE_RL_CROP_CONFIG=/home/zj/rokae_single/record_data/2026-08-17/rl_crop.json

TF_ENABLE_ONEDNN_OPTS=0 \
JAX_PLATFORMS=cpu \
python ../../eval_reward_classifier.py \
  --exp_name=rokae_grasp \
  --data_dir=/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_16-39-20/reward_classifier/grasp \
  --checkpoint_dir=/home/zj/rokae_single/src/reinforcement_learning/checkpoint/reward_classifier/reward_classifier_08_17_grasp \
  --threshold=0.95 \
  --obs_key=observations


#learner


export BOTTLE_DIR=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion

export DEMO_DIR=/home/zj/rokae_single/record_data/2026-08-07/rl_derived/v8_10hz/demo

export ROKAE_RL_CROP_CONFIG=/home/zj/rokae_single/record_data/2026-08-07/rl_crop.json

export ROKAE_REWARD_CLASSIFIER_CKPT=/home/zj/rokae_single/src/reinforcement_learning/checkpoint/reward_classifier/reward_classifier_08_07_grasp

export CHECKPOINT_PATH="$BOTTLE_DIR/bottle_cartesian_eef_v7_grasp_08_07_run_01"

DEMO_DIR="$DEMO_DIR" \
ROKAE_RL_CROP_CONFIG="$ROKAE_RL_CROP_CONFIG" \
ROKAE_REWARD_CLASSIFIER_CKPT="$ROKAE_REWARD_CLASSIFIER_CKPT" \
CHECKPOINT_PATH="$CHECKPOINT_PATH" \
bash "$BOTTLE_DIR/run_learner.sh" --debug



#actor
export BOTTLE_DIR=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion

export DEMO_DIR=/home/zj/rokae_single/record_data/2026-08-07/rl_derived/v8_10hz/demo

export ROKAE_RL_CROP_CONFIG=/home/zj/rokae_single/record_data/2026-08-07/rl_crop.json

export ROKAE_REWARD_CLASSIFIER_CKPT=/home/zj/rokae_single/src/reinforcement_learning/checkpoint/reward_classifier/reward_classifier_08_07_grasp

export CHECKPOINT_PATH="$BOTTLE_DIR/bottle_cartesian_eef_v7_grasp_08_07_run_01"

ROKAE_ALLOW_MOTION=1 \
ROKAE_ACTOR_CROP_CHOICE=n \
ROKAE_RL_CROP_CONFIG="$ROKAE_RL_CROP_CONFIG" \
ROKAE_REWARD_CLASSIFIER_CKPT="$ROKAE_REWARD_CLASSIFIER_CKPT" \
CHECKPOINT_PATH="$CHECKPOINT_PATH" \
LEARNER_IP=127.0.0.1 \
bash "$BOTTLE_DIR/run_actor.sh"
