#!/bin/bash

printf "\n"
echo "--- help ---"
echo "Open: http://localhost:6275"
echo X-version with: './run.sh mas-x'
echo Change ros domain id with: 'ROS_DOMAIN_ID=1 ./run.sh'
printf "\n"

cd $(dirname $0)

# Export both proxy variables for docker compose build args
if [[ -z "${https_proxy}" ]]; then
  export USE_PROXY=false
  export HTTP_PROXY=""
  export HTTPS_PROXY=""
else
  export USE_PROXY=true
  export HTTPS_PROXY="${https_proxy}"
  export HTTP_PROXY="${http_proxy:-${https_proxy}}"
fi

echo "use proxy=${USE_PROXY}"
echo "HTTPS_PROXY=${HTTPS_PROXY}"

# set ROS_DOMAIN_ID
if [[ -z "${ROS_DOMAIN_ID}" ]]; then
  echo "use ROS_DOMAIN_ID=0"
  export MAS_DAEMON_PORT=35430
  export ROS_DOMAIN_ID=0
else
  echo "use ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
  export MAS_DAEMON_PORT=$((35430+${ROS_DOMAIN_ID}))
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID}
fi
echo "use daemon port: ${MAS_DAEMON_PORT}"

xhost +local:
docker compose down
docker compose up --force-recreate --build "$@"
docker compose down
xhost -local:
