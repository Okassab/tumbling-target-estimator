import numpy as np
import matplotlib.pyplot as plt

from dynamics import dcm_from_beta, tilde, B_from_beta, f, g, rk4_step

d = np.array([0.001, 1 , 0.001])
# Angular velocity was scaled using the direction above taken.
# Another option is just taking the 3 values above as our angular velocity, but for more accuracy, we go with the second way.
w = d / np.linalg.norm(d) * 0.0466
w_T = np.transpose(w)
# Inertia matrix values 
I_11 = 16979.74
I_22 = 124801.21
I_33 = 129180.25
# Starting attitude as a quaternion (Euler parameters)
# (1 , 0 , 0 , 0) = no rotation: body axes start lined up with the reference axes
b0 = 1
b1 = 0
b2 = 0
b3 = 0

# Time starting at 0s
t = 0
# Number of turns (we will be watching 10 turns)
turns = 10
# Step size: 1 rad takes t_rad = 1/|w| seconds then we use 100 steps per radian, so delta_t = t_rad / 100
w_size = np.linalg.norm(w)
t_rad = 1 / w_size
delta_t = t_rad / 100
# The time it takes to finish {amount} turns
T = turns * 2 * np.pi * t_rad
# Number of steps over a full loop (currently 5809)
steps = int(round(T / delta_t))

tilde_w = tilde(w)

"""
# Length of vector: (w = sqrt(w_1^2 + w_2^2 + w_3^2))
# length_w = np.linalg.norm(w) 

Using that, we can also calculate T using:
T = 2 * np.pi / np.linalg.norm(w)
"""

I = np.array([[I_11 , 0 , 0],
              [0 , I_22 , 0],
              [0 , 0 , I_33]])

I_inv = np.linalg.inv(I)

beta = np.array([b0, b1, b2, b3])
B_beta = B_from_beta(beta)

# Direction Cosine Matrix gotten using quaternion and it's transpose at t = 0
C = dcm_from_beta(beta)
C_T = np.transpose(C)

# Solving euler rotational equation of motion at t = 0
dot_w = - (I_inv @ tilde_w) @ (I @ w)
# Solving Euler parameter (quaternion) kinematic diff equation at t = 0
dot_beta = (1/2) * (B_beta @ w)
# Calculating Angular Moment at t = 0
N_H_O = C_T @ (I @ w)
# Kinetic Energy Check
KE = (1/2) * (w_T @ I) @ w

w_history = []
t_history = []
C_history = []
print(w)
for s in range(steps):
  w , beta = rk4_step(w , beta , t , delta_t, I_inv, I)
  beta = beta / np.linalg.norm(beta)

  w_history.append(w)

  C = dcm_from_beta(beta)
  C_history.append(C)

  C_T = np.transpose(C)
  N_H = C_T @ (I @ w)
  CCt = C @ C_T

  w_T = np.transpose(w)
  KE = (1/2) * (w_T @ I) @ w

  t = t + delta_t
  t_history.append(t)

# To prove that a flip happened in our Scenario C:
w_hist = np.array(w_history)
t_hist = np.array(t_history)
flips = np.where(np.diff(np.sign(w_hist[:, 1])) != 0)[0]
print(t_hist[flips])        # The timings when w2 happened, aka when the flips occured.

plt.plot(t_hist, w_hist[:, 1])
plt.xlabel("t (s)"); plt.ylabel("w2 (rad/s)")
plt.show()
np.savez("data/scenario_C.npz" , t = np.array(t_history) , C = np.array(C_history) , w = np.array(w_history) , I = I)
