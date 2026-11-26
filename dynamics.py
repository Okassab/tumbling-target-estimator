import numpy as np



# Angular velocity values taken for the made-up satellite
w_1 = 3
w_2 = 2
w_3 = 4
# Inertia matrix values chosen following the rule
I_11 = 4
I_22 = 3
I_33 = 2
# Direction Cosine Matrix and it's transpose at t = 0
C = np.identity(3)
C_T = np.transpose(C)
# Time starting at 0s
t = 0
# Number of turns (we will be watching 10 turns)
turns = 10
# We used 100 steps per radian so we did delta_t = 0.185 / 100 = 0.00185 per step size (rounded to 0.002)
delta_t = 0.002
# The time it takes to finish 10 turns
T = turns * 1.1618
# Number of steps over a full loop (currently 5809)
steps = int(round(T / delta_t))

w = np.array([w_1 , w_2 , w_3]) 
tilde_w = np.array([[0 , -w_3 , w_2],
                    [w_3 , 0 , -w_1],
                    [-w_2 , w_1 , 0]])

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

# Solving euler rotational equation of motion
dot_w = - (I_inv @ tilde_w) @ (I @ w)
# Solving DCM Kinematic Differential Equation
dot_C = - (tilde_w @ C)
# Calculating Angular Moment at t = 0
N_H = C_T @ (I @ w)

w_history = []
C_history = []

for s in range(steps):
  t = t + delta_t

  w = w + dot_w * delta_t
  dot_w = - (I_inv @ tilde_w) @ (I @ w)
  w_history.append(w)

  C = C + dot_C * delta_t
  dot_C = - (tilde_w @ C)
  C_history.append(C)

  C_T = np.transpose(C)
  N_H = C_T @ (I @ w)
  CCt = C @ C_T


# print(w)
# print(C)
print("[C][C]^T : ")
print(CCt)
print("N_H : ")
print(N_H)
# print(N_H)