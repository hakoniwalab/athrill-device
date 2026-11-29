# Parameters of PX4's Gazebo x500 (gz_x500) for stock PX4 px4_fmu-v5 on Athrill with the Gazebo link:
# airframe x500 v2 with its own gains, the gz_x500 rotor geometry, hover thrust and thrust model
# (4001_gz_x500), the EKF/sensor settings of the Hakoniwa run, the motors on AUX1-4, and the light
# board's chips counted as calibrated (BMI055 only, the ICM-20689 is not fitted).
param set SYS_AUTOSTART 4019
param set CA_AIRFRAME 0
param set EKF2_BARO_CTRL 1
param set EKF2_BARO_DELAY 60
param set EKF2_BARO_GATE 5
param set EKF2_BARO_NOISE 2
param set EKF2_DECL_TYPE 3
param set EKF2_GPS_CHECK 1045
param set EKF2_GPS_CTRL 7
param set EKF2_GPS_P_GATE 5
param set EKF2_GPS_P_NOISE 0.5
param set EKF2_GPS_V_GATE 5
param set EKF2_GPS_V_NOISE 0.5
param set EKF2_HDG_GATE 2.6
param set EKF2_HEAD_NOISE 0.3
param set EKF2_HGT_REF 1
param set EKF2_MAG_GATE 3
param set EKF2_MAG_NOISE 0.05
param set EKF2_MAG_TYPE 6
param set EKF2_REQ_EPH 3
param set EKF2_REQ_EPV 5
param set EKF2_REQ_FIX 3
param set EKF2_REQ_NSATS 6
param set EKF2_REQ_PDOP 2
param set EKF2_REQ_SACC 0.5
param set EKF2_GPS_DELAY 100
param set PWM_AUX_FUNC1 101
param set PWM_AUX_FUNC2 102
param set PWM_AUX_FUNC3 103
param set PWM_AUX_FUNC4 104
param set CBRK_SUPPLY_CHK 894281
param set CAL_MAG0_ID 396825
param set CAL_MAG0_PRIO 50
param set SENS_BOARD_X_OFF 0.000001
param set CA_ROTOR_COUNT 4
param set CA_ROTOR0_PX 0.13
param set CA_ROTOR0_PY 0.22
param set CA_ROTOR0_KM 0.05
param set CA_ROTOR1_PX -0.13
param set CA_ROTOR1_PY -0.20
param set CA_ROTOR1_KM 0.05
param set CA_ROTOR2_PX 0.13
param set CA_ROTOR2_PY -0.22
param set CA_ROTOR2_KM -0.05
param set CA_ROTOR3_PX -0.13
param set CA_ROTOR3_PY 0.20
param set CA_ROTOR3_KM -0.05
param set MPC_THR_HOVER 0.60
param set THR_MDL_FAC 0
param set CAL_ACC0_ID 4259850
param set CAL_GYRO0_ID 4325386
param set CAL_ACC1_ID 0
param set CAL_GYRO1_ID 0
param save
