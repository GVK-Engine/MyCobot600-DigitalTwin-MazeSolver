# MyCobot Pro 600 Digital Twin Maze Solver

A camera-guided maze solver where the path is planned in Python, validated on a MATLAB Simscape digital twin first, and only then executed on a real Elephant Robotics MyCobot Pro 600.

**Author:** Vamshikrishna Gadde, MS Robotics and Autonomous Systems, Arizona State University

<p align="center">
  <img src="assets/maze_demo.gif" alt="MyCobot Pro 600 solving the 4x4 maze" width="720">
</p>

The real arm tracing the solved path through the 4x4 maze. [Full quality video](https://drive.google.com/file/d/10m6RMmjIrO7faEvjz9DcI2wtDvdJB6n2/view?usp=drive_link)

---

## What This Project Does

A single overhead image of the maze goes in. A set of joint angles for the real robot comes out. Between those two points the path is solved, converted to robot motion, and checked against a digital twin so the physical arm never runs an unverified trajectory.

---

## Pipeline

| Stage | What happens | Tools |
|-------|--------------|-------|
| 1. Maze capture | AI Kit camera grabs the maze; walls plus start and end blobs are detected | Python, OpenCV, NumPy |
| 2. Maze solution | Maze is converted to a grid and solved with Dijkstra's algorithm | Python |
| 3. IK path generation | Pixel path is mapped to workspace waypoints, then to joint angles with inverse kinematics | MATLAB Robotics Toolbox |
| 4. Digital twin validation | Joint trajectory is replayed on the Simscape model and checked | MATLAB, Simscape Multibody |
| 5. Real robot execution | Verified joint angles are streamed to the arm over TCP sockets | Python, TCP |

---

## The Maze

![4x4 maze map used for the experiment](assets/maze_map.jpg)

The 4x4 maze the robot solves. Start and end points are detected automatically from the camera image.

---

## Execution Snapshots

| Start | Mid run | End |
|:---:|:---:|:---:|
| ![Arm at home position above the maze](assets/run_start.jpg) | ![Arm following the path through the maze](assets/run_mid.jpg) | ![Arm reaching the end point of the maze](assets/run_end.jpg) |

Left to right: home position, mid run along the solved path, arrival at the end point.

---

## Kinematic Model and Digital Twin

The robot is described by a URDF and loaded in MATLAB as a `rigidBodyTree`. The model is verified with forward kinematics before any inverse kinematics is run, then used inside the Simscape digital twin to validate the full trajectory.

- Robot description: [`urdf/myCobot28.urdf`](urdf/myCobot28.urdf)
- Model type: `rigidBodyTree` (MATLAB Robotics Toolbox) and Simscape Multibody
- Validation loop: planned end effector path compared against the twin before deployment

---

## Results

- The 4x4 maze was solved and the arm executed the path precisely.
- Predicted and actual end effector paths deviated by less than 5%.
- The digital twin checked the trajectory before it reached the hardware, which is the main value of the validation loop.

---

## Tech Stack

| Category | Tools |
|----------|-------|
| Programming | Python (OpenCV, NumPy), MATLAB |
| Simulation | Simscape Multibody, Robotics Toolbox |
| Hardware | MyCobot Pro 600, AI Kit camera |
| Control | TCP sockets, URDF based kinematic model |

---

## Repository Layout

```
assets/
    maze_demo.gif
    run_start.jpg
    run_mid.jpg
    run_end.jpg
urdf/
    myCobot28.urdf
README.md
```

---

## References

- [MyCobot Pro 600 documentation](https://docs.elephantrobotics.com/docs/gitbook-en/2-serialproduct/2.3-mycobot_Pro_600/)
- [MATLAB Robotics Toolbox](https://www.mathworks.com/help/robotics/)
- [OpenCV documentation](https://docs.opencv.org/)

---

## Keywords

Digital Twin, Motion Planning, Inverse Kinematics, Python and MATLAB Integration, Autonomous Systems, Real Time Control, Path Optimization, Robotics System Design, Simulation Validation
