"""ROS-agnostic core: SE(3) algebra, pinhole cameras and small statistics helpers.

Conventions (README section 4, "Notation and frames"):

* ``T_a_b`` is a 4x4 float64 matrix that maps points from frame b into frame a,
  so chains read ``T_G_W = T_G_B @ T_B_E @ T_E_W``.
* Pose uncertainty uses right perturbations ``T = T_hat @ exp_se3(xi)`` with
  ``xi = [rho; theta]`` (translation first), after Sola et al. (arXiv 1812.01537).
* SI units everywhere (m, rad, s); timestamps are int64 nanoseconds.
* Optical frames follow OpenCV: x right, y down, z forward.
"""
