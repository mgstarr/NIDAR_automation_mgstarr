# Stop every program of the stack (bracket patterns so pkill never matches this script).
pkill -INT -f "[r]os2 launch"; sleep 3
pkill -9 -f "[g]z sim|[p]arameter_bridge|[s]tatic_transform|[s]im_bridge_node|[p]oint_cloud_xyz|[r]tabmap|[e]kf_node|[r]ange_to_z_node|[b]attery_sim_node|[b]attery_sim_node|[b]attery_sim_node|[e]xplorer_node|[g]oal_planner_node|[c]ontroller_node|[s]afety_hook_node|[s]urvivor_detector_node|[s]urvivor_tagger_node|[r]viz2|[s]urvey_flight|[t]akeoff.py|[c]learance.py|[p]ose_error.py|[s]ave_detections|[m]ission_watch|[g]oal_driver|[f]ly_path|[r]os2 bag"
sleep 1; true
