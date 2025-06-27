import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Load the CSV files
x_ref = pd.read_csv('../data/x_ref.csv', header=None).values  # Reference states
pred_states = pd.read_csv('../data/pred_states.csv', header=None).values  # Predicted states
x0 = pd.read_csv('../data/x0.csv', header=None).values  # Initial state
delta_u_opt = pd.read_csv('../data/delta_u_opt.csv', header=None).values  # Optimal control input

# Ensure row 1000 exists in both matrices
rows, cols = x_ref.shape
row_index = rows - 1 - 200
assert row_index < x_ref.shape[0] and row_index < pred_states.shape[0], "Row index exceeds matrix dimensions"

# Extract the specific row
x_ref_row = x_ref[row_index, :]
pred_states_row = pred_states[row_index, :]
delta_u_opt_row = delta_u_opt[row_index, :]

# Separate the states: y, vy, phi, yawrate, delta
num_states = 6
time_steps = len(x_ref_row) // num_states  # Number of time steps per row

# Reshape rows into (time_steps, num_states)
x_ref_row_reshaped = x_ref_row.reshape((time_steps, num_states))
pred_states_row_reshaped = pred_states_row.reshape((time_steps, num_states))
delta_u_opt_row_reshaped = delta_u_opt_row.reshape((time_steps, 1))

# Extract specific states (y and phi)
y_ref = x_ref_row_reshaped[:, 0]  # State y
y_pred = pred_states_row_reshaped[:, 0]

vy_ref = x_ref_row_reshaped[:, 1]  # State vy
vy_pred = pred_states_row_reshaped[:, 1]

phi_ref = x_ref_row_reshaped[:, 2]  # State phi
phi_pred = pred_states_row_reshaped[:, 2]

r_ref = x_ref_row_reshaped[:, 3]  # State yawrate
r_pred = pred_states_row_reshaped[:, 3]

delta_ref = x_ref_row_reshaped[:, 4]  # State delta
delta_pred = pred_states_row_reshaped[:, 4]

delta_vel_ref = x_ref_row_reshaped[:, 5]  # State delta
delta_vel_pred = pred_states_row_reshaped[:, 5]

# Create subplots for y and phi
plt.figure(figsize=(12, 8))

# Subplot for y
plt.subplot(4, 1, 1)
plt.plot(y_ref, label='Reference y')
plt.plot(y_pred, '--', label='Predicted y')
plt.title('Comparison of State y: Reference vs Predicted')
plt.xlabel('Time Steps')
plt.ylabel('y Value')
plt.legend()
plt.grid()

# Subplot for vy
plt.subplot(4, 1, 2)
plt.plot(vy_pred, '--', label='Predicted vy')
plt.title('State vy Predicted')
plt.xlabel('Time Steps')
plt.ylabel('vy Value')
plt.legend()
plt.grid()

# Subplot for phi
# plt.subplot(4, 1, 2)
# plt.plot(phi_ref, label='Reference phi')
# plt.plot(phi_pred, '--', label='Predicted phi')
# plt.title('Comparison of State phi: Reference vs Predicted')
# plt.xlabel('Time Steps')
# plt.ylabel('phi Value')
# plt.legend()
# plt.grid()

# Subplot for phi
# plt.subplot(4, 1, 2)
# plt.plot(r_ref, label='Reference r')
# plt.plot(r_pred, '--', label='Predicted r')
# plt.title('Comparison of State r: Reference vs Predicted')
# plt.xlabel('Time Steps')
# plt.ylabel('r Value')
# plt.legend()
# plt.grid()

# Subplot for phi
plt.subplot(4, 1, 3)
plt.plot(delta_pred, '--', label='Predicted r')
plt.plot(delta_u_opt_row_reshaped, label='Optimal Control Input')
plt.plot(delta_ref, label='Reference r')
plt.title('State delta Predicted')
plt.xlabel('Time Steps')
plt.ylabel('r Value')
plt.legend()
plt.grid()

plt.subplot(4, 1, 4)
plt.plot(delta_vel_pred, '--', label='Predicted r')
plt.plot(delta_vel_ref, label='Reference r')
plt.title('State delta velocity Predicted')
plt.xlabel('Time Steps')
plt.ylabel('r Value')
plt.legend()
plt.grid()

# Adjust layout and display
plt.tight_layout()
plt.show()
