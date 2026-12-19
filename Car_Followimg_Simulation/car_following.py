import numpy as np
import matplotlib.pyplot as plt


simulation_time = 60
dt = 0.1

leader_position = 50.0
leader_speed = 15.0

follower_position = 0.0
follower_speed = 10.0

leader_acceleration = 0.0
follower_acceleration = 0.5

minimum_gap = 15.0
time_headway = 1.5

controller_gain = 0.4

max_acceleration = 2.0
max_braking = 4.0

relative_speed_gain = 0.8

distance = leader_position - follower_position

print("CAR FOLLOWING SIMULATION")
print("------------------")
print(f"Leader position: {leader_position} m")
print(f"Follower position: {follower_position} m")
print(f"Leader speed: {leader_speed} m/s")
print(f"Follower speed: {follower_speed} m/s")
print(f" Initial distance: {distance} m")

time = np.arange(0, simulation_time + dt, dt)

leader_positions = np.zeros(len(time))
follower_positions = np.zeros(len(time))

leader_speeds = np.zeros(len(time))
follower_speeds = np.zeros(len(time))

leader_positions[0] = leader_position
follower_positions[0] = follower_position

leader_speeds[0] = leader_speed
follower_speeds[0] = follower_speed

for i in range(1, len(time)):

    gap = leader_positions[i-1] - follower_positions[i-1]
    desired_gap = minimum_gap + time_headway * follower_speeds[i-1]

    relative_speed = (leader_speeds[i-1] - follower_speeds[i-1])

    acceleration = (controller_gain * (gap - desired_gap) + relative_speed_gain * relative_speed)
    if i==1:
         print("Raw acceleration:", acceleration)

    acceleration = np.clip(acceleration, -max_braking, max_acceleration)

    if time[i] >= 30:
         leader_acceleration = -6.0
    else:
         leader_acceleration = 0.0

    leader_speeds[i] = max(0, leader_speeds[i-1] + leader_acceleration * dt)     
    leader_positions[i] = leader_positions[i-1] + leader_speeds[i] * dt

    follower_speeds[i] = max(0, follower_speeds[i-1] + acceleration * dt)
    follower_positions[i] = (follower_positions[i-1] + follower_speeds[i] * dt) 

final_distance = leader_positions[-1] - follower_positions[-1]

minimum_distance = np.min(leader_positions - follower_positions)
print("Minimum distance during simulation:", round(minimum_distance, 2), "m")
if minimum_distance >= minimum_gap:
     print("Safety maintained!")
else:
     print("WARNING: Minimum safety distance violated!")

print(f"AFTER {simulation_time} SECONDS")
print("-------------------")
print(f"Leader position: {leader_positions[-1]:.2f} m")
print(f"Follower position: {follower_positions[-1]:.2f} m")
print(f"Distance between vehicles: {final_distance:.2f} m")    
print(f"Leader final speed: {leader_speeds[-1]:.2f} m/s")
print(f"Follower final speed:{follower_speeds[-1]:.2f} m/s")

distances = leader_positions - follower_positions

plt.figure(figsize =(12, 8))

plt.subplot(3, 1, 1)
plt.plot(time, leader_positions,
         label = "Leader")
plt.plot(time, follower_positions, label = "Follower")
plt.ylabel("Position (m)")
plt.title("Car Following Simulation")
plt.legend()
plt.grid()

plt.subplot(3, 1, 2)
plt.plot(time, leader_speeds, label = "Leader speeds")
plt.plot(time, follower_speeds, label = "Follower speeds")
plt.ylabel("Speed (m/s)")
plt.legend()
plt.grid()

plt.subplot(3, 1, 3)
plt.plot(time, distances, label = "Distances")
plt.axhline(y = minimum_gap, color="red", linestyle="--", label="Minimum gap")
plt.xlabel("Time (s)")
plt.ylabel("Distance (m)")
plt.legend()
plt.grid()

plt.tight_layout()
plt.show()
