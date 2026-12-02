### To run demo:
For swarm1:
```bash
source /opt/ros/kilted/setup.bash && ROS_DOMAIN_ID=79
bash src/cooperative_mapping/start.sh   --radius 0.14   --hardware-config "$PWD/src/wheel_ekf_demo/hardware.yaml"   --peer-ssh swarm2
```
For swarm2:
```bash
source /opt/ros/kilted/setup.bash && ROS_DOMAIN_ID=78
bash src/cooperative_mapping/start.sh   --radius 0.14   --hardware-config "$PWD/src/wheel_ekf_demo/hardware.yaml"   --peer-ssh swarm1
```

### Visualization:

On your local machine run the following to start the visualization script:
```bash
ssh -NT -L 127.0.0.1:8767:127.0.0.1:8768 swarm2
```

Connect to `http://127.0.0.1:8768/` in a browser to see results
