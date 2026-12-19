# Filter consistency against the simulator truth (chain_monitor.py, /monitor/kf), one per estimate.
# e = estimate - truth, in the estimate frame (ENU axes, origin at the pursuer); sigma from the
# published covariance. A consistent filter keeps |e| <= 2 sigma about 95 % of the time and the
# NEES near its degrees of freedom (3).
std_msgs/Header header       # stamp of the estimate
float32[3] e_p               # position error [m]
float32[3] e_v               # velocity error [m/s]
float32[3] sigma_p           # sqrt of the position covariance diagonal [m]
float32[3] sigma_v           # [m/s]
float32 nees_p               # e_p' P_p^-1 e_p
float32 nees_v
# Over the last `window` seconds:
float32 window
float32 rmse_p               # |e_p| RMS [m]
float32 rmse_v               # [m/s]
float32 in_2sigma_p          # fraction of samples with every axis |e| <= 2 sigma (0..1)
float32 in_2sigma_v
float32 mean_nees_p
float32 mean_nees_v
# The constant part of the error over the window (e.g. the depth bias of the camera), and the NEES once
# it is taken out: mean over the window of (e - bias)' P^-1 (e - bias). A filter whose only problem is
# a measurement bias has a high mean_nees and a mean_nees_*_unbiased near 3.
float32[3] bias_p            # window mean of e_p [m]
float32[3] bias_v            # [m/s]
float32 mean_nees_p_unbiased
float32 mean_nees_v_unbiased
