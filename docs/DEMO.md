# Demo recording instructions

Recording instructions are provided; no demo recording is included or claimed.

1. Build on Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic and the dependencies in the root README.
2. Start a terminal capture (`script -a demo-session.log`) and launch `intelligent_arm_gazebo simulation.launch.py`.
3. Record the Gazebo and RViz windows with a screen recorder. Show the startup log and `ros2 control list_controllers` output in the capture.
4. For the current milestone, demonstrate only robot spawn, joint-state publication and controller activation. Do not narrate a successful grasp; the manipulation pipeline is not implemented.
5. Keep the raw recording and terminal log with the commit hash, OS/ROS package versions, world file hash and any launch arguments. Add the actual artifact only after reviewing it.
6. For later manipulation recordings, include the requested target pose, planning-scene state, action feedback/result and measured outcome. Clearly label simulated rigid-body contact versus any explicit attachment approximation.
