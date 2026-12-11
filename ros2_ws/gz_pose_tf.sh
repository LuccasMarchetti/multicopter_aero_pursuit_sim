#!/bin/bash
# Attaches the gz::sim::systems::PosePublisher system to the running models, so that
# ros_gz_bridge publishes the `<world> -> <model>` TFs directly on /tf
# (config/gz_bridge_<world>_tf.yaml), without the gazebo_tf_bridge node.
#
# Usage: ./gz_pose_tf.sh [world] [model ...]
#   ./gz_pose_tf.sh lawn                       # default models (GZ_TF_MODELS)
#   ./gz_pose_tf.sh lawn x500_depth_0 X4
# Variables: GZ_TF_MODELS, GZ_TF_RATE (Hz, default 50), GZ_TF_TIMEOUT (s, default 180).
#
# Waits for each model to exist (x500_depth_0 only appears once PX4 is up) and is
# idempotent: if the model's pose topic already exists, it does not attach again.

WORLD=${1:-lawn}
shift
MODELS=("$@")
if [ ${#MODELS[@]} -eq 0 ]; then
  read -r -a MODELS <<< "${GZ_TF_MODELS:-x500_depth_0 X3 X4 Tiltrotor X5}"
fi
RATE=${GZ_TF_RATE:-50}
TIMEOUT=${GZ_TF_TIMEOUT:-180}

PLUGIN_XML="<publish_link_pose>false</publish_link_pose>\
<publish_nested_model_pose>false</publish_nested_model_pose>\
<publish_model_pose>true</publish_model_pose>\
<publish_sensor_pose>false</publish_sensor_pose>\
<publish_collision_pose>false</publish_collision_pose>\
<publish_visual_pose>false</publish_visual_pose>\
<use_pose_vector_msg>true</use_pose_vector_msg>\
<update_frequency>$RATE</update_frequency>"

model_id() {
  gz model -m "$1" 2>/dev/null | grep -oP 'Model: \[\K[0-9]+' | head -n1
}

attach() {  # attach <model>
  local model=$1 id deadline=$((SECONDS + TIMEOUT))
  # `gz topic -l` also lists topics that only have subscribers (e.g. gz_tf_bridge,
  # if the launch comes up first); so it checks that there really is a publisher.
  if gz topic -i -t "/world/$WORLD/model/$model/pose" 2>/dev/null | grep -q '^Publishers'; then
    echo "[gz_pose_tf] $model: already publishes its pose."
    return 0
  fi
  until id=$(model_id "$model") && [ -n "$id" ]; do
    if [ $SECONDS -ge $deadline ]; then
      echo "[gz_pose_tf] $model: not found after ${TIMEOUT}s." >&2
      return 1
    fi
    sleep 1
  done
  if gz service -s "/world/$WORLD/entity/system/add" \
      --reqtype gz.msgs.EntityPlugin_V --reptype gz.msgs.Boolean --timeout 5000 \
      --req "entity: {id: $id}, plugins: [{name: \"gz::sim::systems::PosePublisher\", \
filename: \"gz-sim-pose-publisher-system\", innerxml: \"$PLUGIN_XML\"}]" 2>/dev/null | grep -q true; then
    echo "[gz_pose_tf] $model (id $id): PosePublisher anexado ($RATE Hz)."
  else
    echo "[gz_pose_tf] $model: could not attach the PosePublisher." >&2
    return 1
  fi
}

for m in "${MODELS[@]}"; do
  attach "$m" &
done
wait
