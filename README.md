# CSE-180-Final-Project

The intended system explores a warehouse with a TurtleBot4 in Gazebo, localizes detected people in the map using RGB-D data, and reports confirmed tracks. The current detector source remains a camera-subscription scaffold, as noted below.

- **Detector (Python):** camera subscription scaffold; the current node does not yet publish `Detection2DArray` messages.
- **Person localizer (C++):** synchronizes detections with registered depth, transforms person observations into the map frame, merges repeated observations, publishes RViz markers, and writes a CSV report.
- **Warehouse search (C++):** navigates configured waypoints with MRTP Navigator, waits for the occupancy grid when required, and can print bounded map-based waypoint suggestions for review.

## Team
| Person | GitHub | Owns |
|---|---|---|
| A | Adrian Bugarin | `detector/`, detection range measurement |
| B | Angel Cisneros | `search/`, waypoints, merging markers |

Shared: choosing waypoints in RViz, and testing with extra people

## Repositroy layout

```
project/
├⎯ detector
├⎯ project
├⎯ search
├⎯.gitnore
├⎯ README.md
```

This repo is cloned into the workspace at  `CSE180/src/project/`. Build output (`build/`, `install/`, `log/`)

## Interfaces (agree on these, then keep them fixed)

Fill in the topic names after exploring the running simulation
(`ros2 topic list`, `ros2 topic info`).

| What | Topic | Type |
|---|---|---|
| Color image| TBD | `sensor_msgs/msg/Image` |
| Depth image | TBD | `sensor_msgs/msg/Image` |
| Camera calibration | TBD | `sensor_msgs/msg/CameraInfo` |
| Detections (detector output) | TBD | `vision_msgs/msg/Detection2DArray` |
| Markers (searchoutput) | TBD | `visualization_msgs/msg/MarkerArray` |

Rules: 
- The detector puts an image header into the message output without any change.
- Only `person` class above the confidence threshold is published.
- Confidence threshold: TBD (explain in the report).
- Duplicate merge radius: `M = 0.6 m`. People detected one time are neglected.
- Frames: `map`, `odom`, robot (`base_link`), optical camera frame (TBD).
- All the nodes are launched using `use_sim_time:=true`.

---

## Enviorment: read this first
All the ROS stuff is inside the **Docker container**. You just have Docker and git. The same folder contains two paths:

| Where | Path |
|---|---|---|
| Inside the container | `/MRTP/MRTP/CSE180/src/project` |
| In the terminal | `cd ~/MRTP/MRTP/CSE180/src/project`|

How can one know what to use: A prompt such as `username` refers to
the terminal while a prompt such as `(.venv) root@docker-desktop` refers to
the container. The `docker` command works in the terminal while `ros2` and
`colcon` work in the container. `git` commands are executed in the terminal.

### Start the containers

```bash
make vnc    # noVNC display container, available via http://localhost:8080/vnc.html
make bash   # creates the primary container (do only once)
docker ps   # make note of the CONTAINER ID for the mrtp container
```

You don't need to `make bash` if a container is already there since it creates a new one each time. Just use more terminal windows into the already-existing container using:

```bash
docker exec -it <container_id> bash
```

(`make shell` works the same way if it only identifies one container.) Host networking must be enabled for Docker Desktop.

### Every new container terminal: source in this order

```bash
export ROS_DOMAIN_ID=<your number, e.g. 42 or 43>
source /opt/ros/jazzy/setup.bash
cd /MRTP/MRTP
. install/local_setup.bash
```


Make sure you use a unique `ROS_DOMAIN_ID` than your partner if you are using the same network. This is because ROS discovery broadcasts to the entire subnet, and people's other nodes appearing in your `ros2 topic info` is the most common cause of “ghost” publishers.

### Build (from the workspace root)

```bash
cd /MRTP/MRTP
colcon build --packages-select search detector
. install/local_setup.bash
```


### Build (from the workspace root)

```bash
cd /MRTP/MRTP
colcon build --packages-select search detector
. install/local_setup.bash
```

Rebuild after every C++ modification. Python modifications require a rebuild as well unless you use `--symlink-install` to build.

### Run

Each terminal gets one node each that is launched as follows:

```bash
# 1. simulation (wait for "Managed nodes are active")
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True

# 2. complete warehouse search (detector, localizer, and navigation)
ros2 launch search warehouse_search.launch.xml
```

The warehouse launch starts the detector, `person_localizer`, and `search_node`. Set `suggest_waypoints_only: true` to print occupancy-grid suggestions instead of navigating. Suggested poses use a zero heading and must be checked in RViz before use.

---

## One time setup (how this project was created)

**1. Setup the GitHub repo.** Empty and Private. Add your partner from Settings > Collaborators. If you have options for a README or `.gitignore` on GitHub, you don't need to include them, in order to prevent conflicts when pushing for the first time.

**2. Create the packages, within a container terminal:**

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p /MRTP/MRTP/CSE180/src/project
cd /MRTP/MRTP/CSE180/src/project
ros2 pkg create search --build-type ament_cmake --dependencies rclcpp nav2_msgs sensor_msgs vision_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs
ros2 pkg create detector --build-type ament_python --dependencies rclpy sensor_msgs vision_msgs cv_bridge
```

Include the MRTP `navigation` package (it provides the `Navigator`) in the dependencies of `search` in `CMakeLists.txt` and `package.xml`.

**3. Create the repo, from a terminal:**

```bash
cd ~/MRTP/MRTP/CSE180/src/project
printf 'build/\ninstall/\nlog/\n__pycache__/\n*.pyc\n' > .gitignore
git init -b main
git add .
git commit -m "Create search and detector packages"
git remote add origin https://github.com/YOUR-USERNAME/YOUR-REPO.git
git pull --rebase origin main
git push -u origin main
```

Type the actual URL without angle brackets. In the shell, the angle brackets
mean redirects. The `git pull --rebase` command is required if GitHub created
any files (README, license) when you created your repo. In case there is a
conflict during `git pull` for `.gitignore`, just keep both sets of lines and
then do `git add .gitignore`, `git rebase --continue`, and push. GitHub asks
for password on pushing, use personal access token or `gh auth login`.

**4. Partner clones, in a terminal:**

```bash
cd ~/MRTP/MRTP/CSE180/src
git clone https://github.com/YOUR-USERNAME/YOUR-REPO.git project
```

---

## Git workflow

Execute these commands on your computer.

- Don’t commit into `main` directly, create branch first:
  ```bash
  git checkout -b detector-yolo
  ```
- At the beginning of each session execute `git pull --rebase origin main`.
- Commit changes regularly and push the branch, then make a pull request. It
  will be reviewed quickly and merged.
- Don’t ever use `git push --force` on `main`.
- Model weights bigger than 50 MB are downloaded by a script.

## Git workflow

Do these on your computer.

- Never commit into `main` directly, instead create branch first:
  ```bash
  git checkout -b detector-yolo
  ```
- At the start of each session do `git pull --rebase origin main`.
- Commit changes often and push the branch, open a pull request. This will be
  done quickly.
- Never use `git push --force` on `main`.
- Model weights that are larger than 50 MB are downloaded by a script.


## Git workflow

Do these on the terminal.

- Do not commit into `main` directly, use a branch:
  ```bash
  git checkout -b detector-yolo
  ```
- Pull `origin/main` at the start of each session.
- Commit changes often, then push the branch and open a pull request. Other
  person reviews it briefly and then merges it.
- Never use `git push --force` on `main`.
- Model weights that are larger than 50 MB are downloaded using a script.

## Python dependencies

Because the container gets rebuilt from the image, any pip installs are
lost. Keep `detector/requirements.txt` updated and install as needed:

```bash
pip install -r /MRTP/MRTP/CSE180/src/project/detector/requirements.txt
```

## Troubleshooting

| Symptom | Likely Cause and Solution |
|---|---|
| `mkdir: /MRTP: Read-only file system` |  `/MRTP` exists only in the container. |
| `docker: command not found` | You are in the container. Execute the docker command on the Mac. |
| `colcon: command not found` or `ros2` not found | Either you are not in the container or you have not sourced the workspace. |
| `Package 'gazeboenvs' not found` | You have not sourced the workspace, or you have sourced the wrong folder. Sourcing should be done from `/MRTP/MRTP`. |
| `ros2 node list` or `topic echo` empty despite the running simulation | Different container, different `ROS_DOMAIN_ID` or discovery is stale. Check `docker top <id>` and then `ros2 daemon stop && ros2 daemon start`. |
| `_NODE_NAME_UNKNOWN_` publishers on a topic | There are other nodes running on the same subnet. Set a different `ROS_DOMAIN_ID` for each terminal and restart the simulation. |
| `Timed out waiting for transform base_link to odom` | Startup noise. Wait around 20 seconds. |
| `exit code -9` while terminating the launch process | Nothing unusual. Nav2 has been force-terminated. |
| `git: syntax error near unexpected token newline` | You typed `<repo-url>` literally. Use the actual URL without brackets. |
| `git push` rejected (fetch first) | The remote has commits you don't have. Pull first. `git pull --rebase origin main`. |

---
