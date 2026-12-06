import numpy as np
import math
from dynamics import dcm_from_beta, rk4_step, build_start_state

data = np.load("data/scenario_A.npz")

max_err = np.deg2rad(1.32)
min_err = 0

C_measured_history = []
phi_history = []

step = 5
C_pictures = data['C'][::step]
t_pictures = data['t'][::step]

I_11 = 16979.74
I_22 = 124801.21
I_33 = 129180.25

t = 0
delta_t = data['t'][1] - data['t'][0] # Which gives us about 0.21459

d = np.array([0.025 , 0.033 , 0.0214])
wO = d / np.linalg.norm(d) * 0.0466

true_params = [wO[0] , wO[1], wO[2],  # starting w
               0 , 0 , 0,             # beta 1-3 (the start is beta = (1,0,0,0))
               I_22 / I_11,           # I_22/I_11 ≈ 7.35
               I_33 / I_11]           # I_33/I_11 ≈ 7.61

w , beta , I_inv , I = build_start_state(true_params)
total_steps = len(data['t'])

def predict_C(w, beta, t, delta_t, I_inv , I):
  C_predict_history = []

  for s in range(total_steps):
    w , beta = rk4_step(w , beta , t , delta_t, I_inv , I)
    beta = beta / np.linalg.norm(beta)
    t = t + delta_t
    if s % 5 == 0:
      C_predict = dcm_from_beta(beta)
      C_predict_history.append(C_predict)
  return C_predict_history

for arr in range(len(C_pictures)):
  e1 , e2 , e3 = np.random.normal(loc=0.0 , scale=1.0, size = 3)
  e = np.array([e1 , e2 , e3])
  length = np.linalg.norm(e)
  e1 = e1 / length
  e2 = e2 / length
  e3 = e3 / length

  noise = np.random.uniform(min_err , max_err)

  b0 = math.cos(noise/2)
  b1 = e1*math.sin(noise/2)
  b2 = e2*math.sin(noise/2)
  b3 = e3*math.sin(noise/2)

  beta_noise = np.array([b0, b1, b2, b3])

  C_true = C_pictures[arr]
  C_noise = dcm_from_beta(beta_noise)

  # The C_measured tells us what the camera would give us. 
  # The satellite's true orientation at each picture time, plus a small random error.
  C_measured = C_noise @ C_true
  C_measured_history.append(C_measured)

  # Here we check the noise: we recover C_noise = C_measured · C_trueᵀ and get its angle with Schaub Eq. 3.73
  C_true_T = np.transpose(C_true)
  C_noise = C_measured @ C_true_T
  phi = np.arccos(1/2*(C_noise[0][0] + C_noise[1][1] + C_noise[2][2] - 1))
  phi_history.append(phi)

  '''
  The values we get should have a max close to 1.32, 
                                a min close to 0 and 
                                a median close to 0.66deg.

  print(np.min(np.rad2deg(phi_history))) = 0.0004817780459455639
  print(np.max(np.rad2deg(phi_history))) = 1.319809572689121
  print(np.median(np.rad2deg(phi_history))) = 0.6558466229560284
  '''

C_predict_history = predict_C(w, beta, t, delta_t, I_inv , I)
C_pictures_T = np.transpose(C_pictures, (0, 2, 1))

# C_pred . C_pictures^T = C . C^T = I
C_diff = C_predict_history @ C_pictures_T

C_angle = np.arccos(np.clip(1/2*(C_diff[:,0,0] + C_diff[:,1,1] + C_diff[:,2,2] - 1 ) , -1 , 1))

"""
We check predict_C with the true params where each predicted C should match its picture.
C_diff = C_predict · C_picturesᵀ should be ≈ I, so its angle (Schaub Eq. 3.73)
should be close to 0 for every picture.

print(np.max(np.rad2deg(C_angle))) = 2.091309789151873e-06
"""

C_measured_T = np.transpose(C_measured_history, (0, 2, 1))

def mismatch(params):
  w, beta, I_inv, I = build_start_state(params)
  C_predict_history = predict_C(w, beta, t , delta_t , I_inv, I)

  C_diff = C_predict_history @ C_measured_T
  C_angle = np.arccos(np.clip(1/2*(C_diff[:, 0, 0] + C_diff[:, 1, 1] + C_diff[:, 2, 2] - 1), -1, 1))
  return C_angle

print(np.max(np.rad2deg(mismatch(true_params))))     # should be close to 1.32
print(np.median(np.rad2deg(mismatch(true_params))))  # should be close to 0.66