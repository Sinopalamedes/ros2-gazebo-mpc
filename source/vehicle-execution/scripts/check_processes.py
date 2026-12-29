"""Read-only listing restricted to Gazebo/bridge processes used by this project."""
import subprocess

output = subprocess.check_output(["ps", "-eo", "pid,ppid,pgid,args"], text=True)
for line in output.splitlines():
    if any(pattern in line for pattern in ("/parameter_bridge", "simulation/world.sdf", "gz-sim-server", "vehicle_execution.ros.mpc_node")):
        print(line)
