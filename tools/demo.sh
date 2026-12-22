#!/bin/bash
# Watch a full mission on this screen. On the PC (not in the container), one command:
#
#     bash tools/demo.sh [seed] [plain|textured]
#
# It opens Gazebo and RViz, starts the mission as soon as everything is ready and prints each
# survivor when it is tagged. The final map and list are in results/. Ctrl+C stops everything.
# Loop closure is off. To watch a mission with it, put this in front of the command:
#     AIRMOUSE_SLAM_OVERRIDES=RGBD/ProximityBySpace=true
# Two PCs in the same network that run it at the same time: put ROS_DOMAIN_ID=1 in front on the second.
SEED=${1:-1}; TEXTURE=${2:-plain}

if [ ! -f /.dockerenv ]; then            # on the PC: prepare the container, continue inside it
  cd "$(dirname "$0")/.." || exit 1
  xhost "+SI:localuser:$(id -un)" > /dev/null || exit 1      # its windows may use this screen
  docker compose -f .devcontainer/docker-compose.yml up -d || exit 1
  exec docker exec -it -u ubuntu -e REPO="$PWD" -e TZ="$(timedatectl show -p Timezone --value)" \
    -e AIRMOUSE_SLAM_OVERRIDES -e ROS_DOMAIN_ID airmouse-dev bash /ws/tools/demo.sh "$SEED" "$TEXTURE"
fi

cd /ws || exit 1
source /opt/ros/jazzy/setup.bash
if [ ! -d install/airmouse_tagging ]; then
  echo "First start: building (about a minute)..."
  colcon build --symlink-install || exit 1
fi
source install/setup.bash
bash tools/batch/kill_sim.sh > /dev/null 2>&1                # left over from an earlier run
trap 'exit 0' INT TERM
trap 'echo; echo "Stopping..."; bash tools/batch/kill_sim.sh > /dev/null 2>&1' EXIT
echo "Starting maze $SEED ($TEXTURE walls). Gazebo and RViz open in about 20 seconds."
ros2 launch airmouse_bringup mission.launch.py "seed:=$SEED" "wall_texture:=$TEXTURE" > /tmp/demo.log 2>&1 &
LAUNCH=$!
sleep 20
# "cannot start in ...": already running (the answer to an earlier try got lost on a busy computer)
until timeout 10 ros2 service call /mission/start std_srvs/srv/Trigger 2>/dev/null \
    | grep -q -e "success=True" -e "cannot start in"; do
  if ! kill -0 $LAUNCH 2> /dev/null; then
    tail -15 /tmp/demo.log; echo "The simulation stopped by itself; its last messages are above. Please try again."; exit 1
  fi
  sleep 1
done
echo "Mission started. Survivors are listed here as they are found; the full text is in /tmp/demo.log."
tail --pid=$LAUNCH -n +1 -F /tmp/demo.log 2>/dev/null | stdbuf -oL grep -a -E "mission: |SURVIVOR S|survivor S|MISSION|\]   S[0-9]|result saved|exploration complete|ERROR|died" \
  | stdbuf -oL sed -E -e 's/^\[[^]]*\] (\[[A-Z]*\] \[[0-9.]*\] \[[a-z_]*\]: )?//' -e "s#/ws/results#${REPO:-/ws}/results#" \
      -e '/Failed to meet update rate/d' \
      -e 's/^\[rviz2-[0-9]*\]: process has died.*/RViz was closed. The mission goes on without it./' \
      -e '/result saved/a The mission is over. Gazebo and RViz stay open; Ctrl+C here closes everything.'
