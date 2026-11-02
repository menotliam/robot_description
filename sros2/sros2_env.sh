# sros2_env.sh - PSE_ROS_WT_07: cac ham ngan de bat/tat SROS2 trong mot terminal.
#   source ~/ros2_ws/src/robot_description/sros2/sros2_env.sh
#   sec_on      # bat bao mat, che do Enforce, keystore ~/sros2_demo/demo_keystore
#   sec_off     # tat bao mat
#   udp_only    # Fast DDS chi dung UDP (de tcpdump bat duoc goi tin tren loopback)
#   udp_default # tro lai transport mac dinh (SHM + UDP)
#   sec_status  # in cac bien dang dat

WT07_SROS2_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

sec_on() {
  export ROS_SECURITY_KEYSTORE=${1:-$HOME/sros2_demo/demo_keystore}
  export ROS_SECURITY_ENABLE=true
  export ROS_SECURITY_STRATEGY=Enforce
  sec_status
}

sec_off() {
  export ROS_SECURITY_ENABLE=false
  unset ROS_SECURITY_STRATEGY
  sec_status
}

udp_only() {
  export FASTRTPS_DEFAULT_PROFILES_FILE=$WT07_SROS2_DIR/fastdds_udp_only.xml
  sec_status
}

udp_default() {
  unset FASTRTPS_DEFAULT_PROFILES_FILE
  sec_status
}

sec_status() {
  echo "RMW=$RMW_IMPLEMENTATION ENABLE=${ROS_SECURITY_ENABLE:-false} STRATEGY=${ROS_SECURITY_STRATEGY:-} KEYSTORE=${ROS_SECURITY_KEYSTORE:-} PROFILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-<mac dinh>}"
}
