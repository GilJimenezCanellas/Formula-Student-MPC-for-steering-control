import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Load the CSV files
x_ref = pd.read_csv('../data/x_ref.csv', header=None).values  # Reference states
pred_states = pd.read_csv('../data/pred_states.csv', header=None).values  # Predicted states

# Ensure row 1000 exists in both matrices
rows, cols = x_ref.shape
row_index = rows - 1
assert row_index < x_ref.shape[0] and row_index < pred_states.shape[0], "Row index exceeds matrix dimensions"

# Extract the specific row
x_ref_row = x_ref[row_index, :]
pred_states_row = pred_states[row_index, :]

# Separate the states: y, vy, phi, yawrate, delta
num_states = 5
time_steps = len(x_ref_row) // num_states  # Number of time steps per row

# Reshape rows into (time_steps, num_states)
x_ref_row_reshaped = x_ref_row.reshape((time_steps, num_states))
pred_states_row_reshaped = pred_states_row.reshape((time_steps, num_states))

# Extract specific states (y and phi)
y_ref = x_ref_row_reshaped[:, 0]  # State y
y_pred = pred_states_row_reshaped[:, 0]

phi_ref = x_ref_row_reshaped[:, 2]  # State phi
phi_pred = pred_states_row_reshaped[:, 2]

# Create subplots for y and phi
plt.figure(figsize=(12, 8))

# Subplot for y
plt.subplot(2, 1, 1)
plt.plot(y_ref, label='Reference y')
plt.plot(y_pred, '--', label='Predicted y')
plt.title('Comparison of State y: Reference vs Predicted')
plt.xlabel('Time Steps')
plt.ylabel('y Value')
plt.legend()
plt.grid()

# Subplot for phi
plt.subplot(2, 1, 2)
plt.plot(phi_ref, label='Reference phi')
plt.plot(phi_pred, '--', label='Predicted phi')
plt.title('Comparison of State phi: Reference vs Predicted')
plt.xlabel('Time Steps')
plt.ylabel('phi Value')
plt.legend()
plt.grid()

# Adjust layout and display
plt.tight_layout()
plt.show()
