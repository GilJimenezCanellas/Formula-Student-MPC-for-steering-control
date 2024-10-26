# LTV MPC Evaluation

**Author:** Gil Jiménez Canellas

This project contains various evaluations and calculations aimed at validating and optimizing the Linear Time-Varying Model Predictive Control (LTV-MPC) for vehicle dynamics control in autonomous racing.

## Linear Model Evaluation

The first step is to validate the linearization to ensure that it closely approximates the behavior of the non-linear vehicle model. This evaluation is conducted using the files in the `linear_model_evaluation` folder, which includes:

- **linearization_justification.mlx**: A live script explaining the rationale behind model linearization.
- **ltv_model.m**: A comparison of the linear model against real data from the vehicle.
- **linear_vs_nonlinear_model.m**: A comparison between the linear model, the non-linear model (currently used in the MPC), and actual vehicle data.
- **linear.m** and **nonlinear.m**: Functions that calculate the updated states based on the current state and input for both linear and non-linear approaches.

![alt text](doc/linear_model.png)

Through this evaluation, we conclude that the models align well except during abrupt steering changes, which cause high slip angles at the front axle. This results in some deviation from the arctan simplification, leading to increased lateral forces. However, as long as the slip angle remains low, the linearization holds valid.

## LTV-MPC Evaluation

Next, we evaluate the optimal control approach used in the LTV-MPC. Explanations and results are provided in the live script `ltv_mpc.mlx`.

![alt text](doc/ltv_mpc_step_response.png)

In a simple stationary scenario with basic reference points, the control technique demonstrates successful convergence, indicating effective performance of the LTV-MPC.

## TODO

Implement this approach in C++ within a ROS framework to enable real-time execution.

NOTE: Before executing any script, run the **Parameters.m** script, which contains the vehicle and mpc parameters used in all the project.