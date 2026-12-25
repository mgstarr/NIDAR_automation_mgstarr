#!/bin/bash
# One headless Gazebo mission: mission_run.sh <seed> <lidar> [texture] [rtf] [timeout_s]
# Env: GT=true|false (use_ground_truth, default true), GUI=true (Gazebo and RViz on screen),
#      CALL_SRV/CALL_AFTER (service test),
#      DROP_TOPIC/DROP_AFTER (kill a sensor topic's bridge mid-flight: localization-loss test).
# Logs: /tmp/mission_<seed>_<lidar>.log (state changes, clearance), bag /tmp/mission_bag_<seed>_<lidar>,
#       result picture and survivor list in results/<date_time>/
SEED=${1:-1}; LIDAR=${2:-true}; TEX=${3:-plain}; RTF=${4:-1.0}; TMO=${5:-2400}
source /opt/ros/jazzy/setup.bash; source /ws/install/setup.bash; cd /ws
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0
LOG=/tmp/mission_${SEED}_${LIDAR}.log; : > $LOG
bash tools/batch/kill_sim.sh >/dev/null 2>&1
ros2 launch airmouse_bringup mission.launch.py seed:=$SEED use_lidar:=$LIDAR wall_texture:=$TEX \
    use_ground_truth:=${GT:-true} gui:=${GUI:-false} rviz:=${GUI:-false} real_time_factor:=$RTF > /tmp/mission_launch.log 2>&1 &
sleep 25
rm -rf /tmp/mission_bag_${SEED}_${LIDAR}
ros2 bag record -o /tmp/mission_bag_${SEED}_${LIDAR} /ground_truth/odom /mission/state /nav/path /detection/survivors > /dev/null 2>&1 &
python3 tools/batch/save_detections.py /tmp/detections_${SEED}_${LIDAR} > /dev/null 2>&1 &
python3 tools/pose_error.py >> $LOG 2>&1 &
PE=$!
python3 tools/clearance.py --layout src/airmouse_description/worlds/generated/seed_${SEED}_${TEX} >> $LOG 2>&1 &
CL=$!
# On a busy computer the answer can get lost: the mission starts, but the caller waits for ever.
# Ask again ("cannot start in ..." means it is already running), for at most 2 minutes.
for _ in $(seq 12); do
  timeout 10 ros2 service call /mission/start std_srvs/srv/Trigger 2>&1 | tee -a $LOG \
    | grep -q -e 'success=True' -e 'cannot start in' && break
done
T0=$(date +%s)
# Optional localization-loss test: DROP_AFTER=<wall seconds> stops the sensor-odometry node
# (icp_odometry / rgbd_odometry), as if its sensor topic had dropped out.
if [ -n "$DROP_AFTER" ]; then
  ( sleep $DROP_AFTER; echo "$(( $(date +%s) - T0 ))s DROP sensor odometry" >> $LOG;
    pkill -9 -f "[r]tabmap_odom/" ) &
fi
# Optional mid-mission service test: CALL_SRV=abort|return_home CALL_AFTER=<wall seconds>
if [ -n "$CALL_SRV" ]; then
  ( sleep ${CALL_AFTER:-120}; echo "$(( $(date +%s) - T0 ))s CALL /mission/$CALL_SRV" >> $LOG;
    timeout 30 ros2 service call /mission/$CALL_SRV std_srvs/srv/Trigger | grep -a response -A1 >> $LOG ) &
fi
python3 tools/mission_watch.py --timeout $TMO >> $LOG
sleep 3
# Map accuracy against the maze's ground-truth layout (Phase 2 scorer).
mkdir -p /tmp/maps
python3 tools/save_map.py --name mission_${SEED}_${LIDAR} --out-dir /tmp/maps --seed $SEED > /dev/null 2>&1 \
  && python3 tools/score_map.py --map /tmp/maps/mission_${SEED}_${LIDAR}.yaml \
       --layout src/airmouse_description/worlds/generated/seed_${SEED}_${TEX}/layout.yaml 2>/dev/null \
     | sed 's/^/MAP SCORE /' >> $LOG
kill -INT $CL $PE; sleep 5
pkill -INT -f "[r]os2 bag record"; pkill -INT -f "[s]ave_detections"; sleep 2
grep -a -E "mission:|exploration complete|return budget|no path home|geofence|localization|blacklisted" /tmp/mission_launch.log | tail -25 >> $LOG
cp /tmp/mission_launch.log /tmp/mission_launch_${SEED}_${LIDAR}.log
bash tools/batch/kill_sim.sh >/dev/null 2>&1
ros2 bag reindex /tmp/mission_bag_${SEED}_${LIDAR} -s mcap > /dev/null 2>&1
python3 tools/mission_report.py --bag /tmp/mission_bag_${SEED}_${LIDAR} --seed $SEED --tags "$(ls -t results/*/survivors.json | head -1)" 2>/dev/null | grep -E '^(seed|TAGS)' >> $LOG
echo "DONE seed $SEED lidar $LIDAR" >> $LOG
