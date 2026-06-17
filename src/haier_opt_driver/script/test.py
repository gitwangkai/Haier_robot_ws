import timeit
import sys
sys.path.insert(0, '.')
from second_version import DecoupledWristKinematics
import numpy as np

engine = DecoupledWristKinematics()
print('Warmup...')
# Warmup
for _ in range(50):
    engine.inverse_kinematics(5.0, 3.0)
    engine.forward_kinematics(np.radians(5.0), np.radians(-3.0), 5.0, 3.0)

# ---- Benchmark IK ----
n_ik = 10000
t0 = timeit.default_timer()
for i in range(n_ik):
    p = (i % 24) - 12.0
    r = (i % 12) - 6.0
    engine.inverse_kinematics(p, r)
t_ik = timeit.default_timer() - t0
print(f'IK: {n_ik} calls in {t_ik:.3f}s → {t_ik/n_ik*1e6:.2f} µs/call')

# ---- Benchmark FK ----
n_fk = 2000
t0 = timeit.default_timer()
for i in range(n_fk):
    engine.forward_kinematics(np.radians(5.0), np.radians(-3.0), 5.0, 3.0)
t_fk = timeit.default_timer() - t0
print(f'FK: {n_fk} calls in {t_fk:.3f}s → {t_fk/n_fk*1e6:.2f} µs/call')

# ---- Benchmark FK cold-start ----
n_fk_cold = 1000
t0 = timeit.default_timer()
for i in range(n_fk_cold):
    engine.forward_kinematics(np.radians(8.0), np.radians(4.0), 0.0, 0.0)
t_fk_cold = timeit.default_timer() - t0
print(f'FK(cold): {n_fk_cold} calls in {t_fk_cold:.3f}s → {t_fk_cold/n_fk_cold*1e6:.2f} µs/call')

# ---- Benchmark Jacobian ----
n_jac = 500
t0 = timeit.default_timer()
for i in range(n_jac):
    engine.get_full_decoupled_jacobian(5.0, 3.0)
t_jac = timeit.default_timer() - t0
print(f'Jacobian: {n_jac} calls in {t_jac:.3f}s → {t_jac/n_jac*1e6:.2f} µs/call')

# ---- Benchmark Ellipse Sweep (3600 pts) ----
t0 = timeit.default_timer()
res = engine.sweep_ellipse_constraint(12.0, 6.0, step_deg=0.1, fk_verify=True)
t_sw = timeit.default_timer() - t0
print(f'Ellipse sweep (3600pts, IK+FK): {t_sw:.3f}s → {t_sw/3600*1e6:.2f} µs/pt')

print()
print('=== SUMMARY ===')
print(f'IK  per call: {t_ik/n_ik*1e6:6.1f} µs  (C++ est: ~{t_ik/n_ik*1e6/30:4.1f} µs, 30x faster)')
print(f'FK  per call: {t_fk/n_fk*1e6:6.1f} µs  (C++ est: ~{t_fk/n_fk*1e6/40:4.1f} µs, 40x faster)')
print(f'Jac per call: {t_jac/n_jac*1e6:6.1f} µs  (C++ est: ~{t_jac/n_jac*1e6/35:4.1f} µs, 35x faster)')
