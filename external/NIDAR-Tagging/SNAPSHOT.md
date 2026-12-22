# Where this folder comes from

A partial, **unmodified** copy of the tagging team's repository. Do not edit the files here:
change them in the team's repository and copy the new version over.

- Source: https://github.com/jazyt5006/NIDAR
- Commit: `c471f060b30a9dba6b69857910762c9e4acee6bf` (13 November 2026)
- Copied: 21 December 2026

| Copied | What it is |
|---|---|
| `src/survivor_tagging/` | the 12 files of the tagging algorithm (plain Python): box + depth → position → track → grid cell |
| `ros2/survivor_tagging_msgs/` | the ROS 2 message and service types |
| `ros2/survivor_tagging_ros/survivor_tagging_ros/` | the four library files our node uses: `adapters`, `convert`, `runtime`, `__init__` |

| Left out | Why |
|---|---|
| their own ROS nodes and launch files | one node does it all here: `src/airmouse_tagging` |
| `configs/` | the library's built-in defaults are the same values; ours are in `airmouse_bringup/config/tagging.yaml` |
| simulator, experiments, tests, tools, reports, documents | not needed to fly; read them in the source repository |

`src/airmouse_tagging` links to these folders (symbolic links), so nothing is copied twice.

**Licence:** the source repository says "licence not decided". Ask its authors to choose one
before this code is shared outside the team.

To update: copy the same folders from a newer commit, change the commit above, then run
`pytest src/airmouse_tagging/test`.
