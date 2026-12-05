import numpy as np

def dcm_from_beta(beta):
  b0, b1, b2, b3 = beta
  return np.array([[b0**2 + b1**2 - b2**2 - b3**2 , 2*(b1*b2 + b0*b3) , 2*(b1*b3 - b0*b2)],
                  [2*(b1*b2 - b0*b3) , b0**2 - b1**2 + b2**2 - b3**2 , 2*(b2*b3 + b0*b1)],
                  [2*(b1*b3 + b0*b2) , 2*(b2*b3 - b0*b1) , b0**2 - b1**2 - b2**2 + b3**2],])

def tilde(w):
  w_1, w_2, w_3 = w
  return np.array([[0 , -w_3 , w_2],
                    [w_3 , 0 , -w_1],
                    [-w_2 , w_1 , 0]])

def B_from_beta(beta):
  b0, b1, b2, b3 = beta
  return np.array([[-b1 , -b2 , -b3],
                    [b0 , -b3 , b2],
                    [b3 , b0 , -b1],
                    [-b2 , b1 , b0]])

def f(w , t, I_inv, I):
  tilde_w = tilde(w)
  dot_w = - (I_inv @ tilde_w) @ (I @ w)
  return dot_w

def g(beta , w , t):
  B_beta = B_from_beta(beta)
  dot_beta = (1/2) * (B_beta @ w)
  return dot_beta

def rk4_step(w , beta, t , delta_t, I_inv, I):
  k1_w = f(w , t, I_inv, I)
  k1_b = g(beta, w , t)

  k2_w = f(w + (1/2)*(k1_w)*(delta_t) , t + (1/2)*(delta_t), I_inv, I)
  k2_b = g(beta + (1/2)*(k1_b)*(delta_t) , w + (1/2)*(k1_w)*(delta_t) , t + (1/2)*(delta_t))

  k3_w = f(w + (1/2)*(k2_w)*(delta_t) , t + (1/2)*(delta_t), I_inv, I)
  k3_b = g(beta + (1/2)*(k2_b)*(delta_t) , w + (1/2)*(k2_w)*(delta_t) , t + (1/2)*(delta_t))

  k4_w = f(w + (k3_w)*(delta_t) , t + delta_t, I_inv, I)
  k4_b = g(beta + (k3_b)*(delta_t) , w + (k3_w)*(delta_t) , t + delta_t)

  w = w + (1/6) * (k1_w + 2 * k2_w + 2 * k3_w + k4_w) * delta_t
  beta = beta + (1/6) * (k1_b + 2 * k2_b + 2 * k3_b + k4_b) * delta_t
  return w , beta

def build_start_state(guess):
 # The 8 numbers of a starting guess the satellite uses: w (3), starting beta1-3 (3), inertia ratios (2)
 # Inputs rk4_method needs to move the satellite forward
 w1, w2, w3, b1, b2, b3, ratio_2, ratio_3 = guess

 w = np.array([w1, w2, w3])

# beta0 from the constraint b0^2 + b1^2 + b2^2 + b3^2 = 1 (Schaub Eq. 3.92)
 b0 = np.sqrt(1 - b1**2 - b2**2 - b3**2)
 beta = np.array([b0, b1, b2, b3])

# Inertia with I11 fixed at 1, the other two from the guessed ratios
 I = np.diag([1.0, ratio_2, ratio_3])
 I_inv = np.linalg.inv(I)
 return w, beta, I_inv , I

