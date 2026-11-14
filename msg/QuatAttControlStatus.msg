# Status of the quaternion attitude controllers (mc_quat_lipschitz_att, mc_quat_pd_att, mc_quat_ftsmc_att).
# Physical quantities for the SITL validation of the Lipschitz quaternion controller.

uint64 timestamp          # time since system start (microseconds)
uint64 timestamp_sample   # timestamp of the gyro sample the torque is based on (microseconds)

uint8 CONTROLLER_NATIVE = 0
uint8 CONTROLLER_LIPSCHITZ = 1
uint8 CONTROLLER_PD = 2
uint8 CONTROLLER_FTSMC = 3
uint8 controller          # which module produced this sample

bool active               # true if this module published vehicle_torque_setpoint this sample
float32 dt                # controller step [s]

float32[4] q_e            # quaternion error Q_d^-1 * Q (scalar first, q0e >= 0)
float32[4] q_d              # desired attitude used by the law (scalar first)
float32 ref_time          # time on the analytic reference (MC_QA_REF_MODE = 1) [s], -1 if the setpoint stream is used
float32[3] omega_tilde    # body rate error Omega - R_e^T Omega_d [rad/s]
float32[3] omega_d        # desired body rate used as feedforward [rad/s] (desired body frame)
float32[3] omega_d_dot    # desired body angular acceleration used as feedforward [rad/s^2]

float32[3] torque_nm      # control torque after component-wise saturation [N m]
float32[3] torque_unsat_nm # control torque before saturation [N m]
float32[3] torque_norm    # normalized torque published to vehicle_torque_setpoint
bool saturated            # component-wise saturation at tau_max active
float32 lyapunov          # V (Eq. 46) with the module's gains (Lipschitz controller only)
float32[3] sliding        # sliding variable (QFTSMC only)
uint8 ff_mode             # 0 none, 1 Omega_d, 2 Omega_d and dOmega_d
