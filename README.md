## Molly SLAM 3D

A personal repository dedicated to my learning journey in robotics using **ROS2 Jazzy**. 

After years of diving deep into software engineering down to the low-level programming stage, I wanted to taste something new just for fun. Built upon my existing programming fundamentals, this project is my sandbox to explore and understand the intricate mutual bridge between electronic hardware and software logic.

### Diagram :
## Flow
```mermaid
flowchart TD
    A["Pengguna: instruksi suara"] --> B["Voice / NLP di laptop"]
    B --> C["Structured Task"]
    C --> D["Task Planner & Validation"]
    D --> E["Peta 3D / Semantic Map"]
    E --> F["Navigation Goal"]
    F --> G["Nav2"]
    G --> H["/cmd_vel"]
    H --> I["ROS 2 di Raspberry Pi"]
    I --> J["ESP32 Bridge"]
    J --> K["PID + Motor Driver"]
    K --> L["Robot bergerak"]

    M["Camera 3"] --> N["Visual Perception / SLAM"]
    O["RPLIDAR"] --> P["Laser Scan"]
    Q["Encoder + IMU"] --> R["Odometry / Motion"]
    N --> E
    P --> E
    R --> E

    L --> R
```
## Power Supply
<img width="936" height="1078" alt="image" src="https://github.com/user-attachments/assets/d4ccb880-3213-4c18-afef-097617fdc9f2" />


### Software :
- ROS 2 Jazzy
- Ubuntu 24.0
- Gazebo (for Simulation)
- Libcamera checkout ![Cumera documentation](https://github.com/Jocerdikiawann/molly-slam-robot/blob/master/scripts/CUMera.md)

### Component :
- RPLIDAR A1M8
- Breadboard (5 unit)
- Kabel AWG 22 (15 Meter)
- Kabel AWG 24 (10 Meter)
- PCB (5 Unit)
- Motor Driver TB6612FNG
- DC Motor JGA25-370 (2 Unit)
- Raspberry 4B
- Raspberry Cam Module 3
- Wago Connector 221 (5 Buah)
- Screw Terminal (150 Buah)
- Laptop Advan AI Gen Ultra (Untuk Computer Vision Raspberry ga bakal kuat, nabung beli jetson orin nano)
- Baterai holder 2 Slot
- Lion baterai 18650 (2 Buah)
- IMU GY-85

### Additional Note
- ![Mapping PIN](https://github.com/Jocerdikiawann/molly-slam-robot/blob/master/mapping_pin.md)
- ![Remember Note](https://github.com/Jocerdikiawann/molly-slam-robot/blob/master/note.md)
- ![Camera documentation](https://github.com/Jocerdikiawann/molly-slam-robot/blob/master/scripts/CUMera.md)
- ![Calibration GY-85](https://github.com/Jocerdikiawann/molly-slam-robot/blob/master/molly-imu/README.md)
