# add proxy variables
if [[ -z "${https_proxy}" ]]; then
  echo "no proxy"
  export USE_PROXY=false
  export HTTPS_PROXY=""
else
  echo "set proxy to ${https_proxy}"
  export USE_PROXY=true
  export HTTPS_PROXY=${https_proxy}
fi

ROS_DISTRO=lyrical

docker build $* --progress=plain --tag fkie:${ROS_DISTRO}_mas . --build-arg ROS_DISTRO=${ROS_DISTRO} USE_PROXY=${USE_PROXY} --build-arg HTTPS_PROXY=${HTTPS_PROXY}
