import numpy as np
import mujoco
import mujoco.viewer
from controller import NMPCController
from filter import UnscentedKalmanFilter
from scipy.signal import welch, find_peaks
import matplotlib.pyplot as plt
from diagnostics import run_frequency_diagnostics, plot_inertia_evolution, plot_timeseries
from sensitivity_analysis import calculate_sensitivity
import time

def get_constant_speed_joint_ref(t, amplitude, freq_hz, offset=0.0):
    """
    Generates a mathematically continuous constant-speed triangle wave for joint space.
    """
    omega = 2.0 * np.pi * freq_hz
    q_target = amplitude * np.sin(omega * t) + offset
    return q_target

def main():
    # 1. Setup
    model = mujoco.MjModel.from_xml_path('3DoFarm.xml') # Holds your 4-DoF actuator setup
    data = mujoco.MjData(model)

    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)

    # MATCH THE TIMESTEPS
    dt = 0.02
    model.opt.timestep = 0.0002
    controller = NMPCController(dt=dt, horizon=10)
    ukf = UnscentedKalmanFilter(dt=dt) 
    
    # Initialize control tracking profiles
    u_prev = np.zeros(4)
    
    # Diagnostic Trajectory Parameters (Simulating Hexapod Constant Speed Sweep)
    sweep_amplitude = 0.4  # Radians
    sweep_frequency = 0.2  # Hz (Back and forth cycle speed)
    joint_2_offset = 0.8   # Nominal center position for the sweeping joint
    
    # Fault Injection Parameters (Simulating a 6.0 Hz ballscrew/nut defect on Joint 2)
    fault_frequency = 6.0  # Hz
    fault_amplitude = 1.8  # Torque disturbance magnitude
    
    # Data logging for frequency analysis
    acc_history = []
    torque_history = []
    torque_command = []
    M_inv_history = []
    joint_names = ['Joint 1 (Base)', 'Joint 2 (Shoulder)', 'Joint 3 (Elbow)', 'Joint 4 (Wrist)']
    # Real-Time Task Execution Time Logs (in milliseconds)
    t_ukf_ms = []
    t_nmpc_ms = []
    t_id_ms = []
    t_diag_ms = []

    print("Starting Diagnostic Run. Close the viewer window to process frequency analysis.")

    spring_joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'joint2_flex')


    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            sim_time = data.time

            
            # Drop the stiffness from 50,000 to 5,000 to simulate mechanical softening
            model.jnt_stiffness[spring_joint_id] = 50000.0
            
            # --- 1. SENSOR (Hardware Reality with Noise) ---
            raw_sensor_bus = np.array(data.sensordata)
            noisy_pos = raw_sensor_bus[0:4] + np.random.normal(0, 0.003, 4) 
            noisy_vel = raw_sensor_bus[4:8] + np.random.normal(0, 0.01, 4)
            z_meas = np.concatenate((noisy_pos, noisy_vel))

            # --- 2. STATE ESTIMATION (The UKF Pipeline) ---
            t0 = time.perf_counter()
            ukf.predict(u_prev)
            q_est, dq_est = ukf.update(z_meas)
            t_ukf_ms.append((time.perf_counter() - t0) * 1000.0)

            # --- 3. CONSTANT-SPEED REFERENCE GENERATION ---
            # Generate the constant speed profile for Joint 2 (Shoulder)
            q_ref_joints = np.zeros(4)
            q_ref_joints[0] = 0.0
            q_ref_joints[1] = get_constant_speed_joint_ref(sim_time, sweep_amplitude, sweep_frequency, joint_2_offset)
            q_ref_joints[2] = -0.6  # Hold stationary to capture cross-coupled fault propagation
            q_ref_joints[3] = 0.0
            
            # Map the joint space reference trajectory to Cartesian target positions for the NMPC
            dynamic_target_pos = np.array(controller.kin.forward_kinematics_sym(q_ref_joints)).flatten()

            # Keep the background obstacle tracking active
    

            # --- 4. CONTROL LOOP ---
            t0 = time.perf_counter()
            try:
                optimal_acc = controller.solve(q_est, dq_est, dynamic_target_pos)
            except Exception as e:
                print(f"Solver failed: {e}")
                optimal_acc = np.zeros(4)
            t_nmpc_ms.append((time.perf_counter() - t0) * 1000.0)
            u_prev = optimal_acc.copy()

            # --- 5. REAL-WORLD FAULT INJECTION & PHYSICS UPDATE ---
   # 1. Map the 4 optimal accelerations to the correct 5 MuJoCo DoF indices
            t0 = time.perf_counter()
            data.qacc[0] = optimal_acc[0]  # joint1
            data.qacc[1] = optimal_acc[1]  # joint2 (dummy motor)
            data.qacc[2] = 0.0             # joint2_flex (Assume zero acceleration for the rigid inverse dynamics calculation)
            data.qacc[3] = optimal_acc[2]  # joint3 (elbow)
            data.qacc[4] = optimal_acc[3]  # joint4 (wrist)

            # 2. Run inverse dynamics to get required feedforward torques
            mujoco.mj_inverse(model, data)

            # 3. Extract the calculated torques ONLY for the actuated joints
            applied_torque = np.zeros(4)
            applied_torque[0] = data.qfrc_inverse[0]
            applied_torque[1] = data.qfrc_inverse[1]
            applied_torque[2] = data.qfrc_inverse[3]  # Skip index 2 (the spring)
            applied_torque[3] = data.qfrc_inverse[4]  # Map index 4 (wrist DoF) to index 3 (wrist actuator)
            t_id_ms.append((time.perf_counter() - t0) * 1000.0)

            # 4. INJECT HARDWARE FAULT
            torque_ripple = fault_amplitude * np.sin(2.0 * np.pi * fault_frequency * sim_time)
            applied_torque[1] += torque_ripple

            # 5. Send to actuators
            data.ctrl[:4] = applied_torque

            
            
            for _ in range(100):
                mujoco.mj_step(model, data)
                
            # --- 6. LOGGING VELOCITY RESIDUALS ---
            # Quantify the deviation between the noisy sensor reality and what the clean UKF model expected
            t0 = time.perf_counter()
            current_acc_residual = (data.qacc[[0, 1, 3, 4]] - optimal_acc).copy()

            
            # Extract Inertia Matrix M(q)
            nv = model.nv 
            M_dense = np.zeros((nv, nv))
            mujoco.mj_fullM(model, M_dense, data.qM)

            actuated_indices = [0, 1, 3, 4]
            M_arm = M_dense[np.ix_(actuated_indices, actuated_indices)]

            M_inv = np.linalg.inv(M_arm)
            
            # NEW: Log the Shoulder Diagonal [1, 1] and Elbow Cross-Coupling [2, 1]
            M_inv_history.append([M_inv[1, 1], M_inv[2, 1]])
            
            # Calculate Torque Residual
            current_torque_residual = M_arm @ current_acc_residual
            t_diag_ms.append((time.perf_counter() - t0) * 1000.0)
            # Append to distinct histories
            acc_history.append(current_acc_residual)
            torque_history.append(current_torque_residual)
            torque_command.append(optimal_acc)
            

            if len(acc_history) % 50 == 0:
                print(f"Simulation Time: {sim_time:.2f} seconds")
            
            viewer.sync()

    # --- REAL-TIME PROFILING SUMMARY ---
    if len(t_nmpc_ms) > 10:
        # Skip the first 5 steps to exclude solver cold-start/JIT warmup
        tasks = {
            "UKF (State Estimation)": np.array(t_ukf_ms[5:]),
            "NMPC (CasADi/IPOPT)   ": np.array(t_nmpc_ms[5:]),
            "Inverse Dynamics      ": np.array(t_id_ms[5:]),
            "Online Diagnostics    ": np.array(t_diag_ms[5:]),
        }
        print("\n=== REAL-TIME EXECUTION PROFILE (Period T = {:.1f} ms) ===".format(dt * 1000.0))
        print(f"{'Task':<24} | {'Mean (ms)':>9} | {'P99 (ms)':>9} | {'WCET (ms)':>9} | {'Util (WCET/T)':>13}")
        print("-" * 76)
        total_wcet = 0.0
        for name, arr in tasks.items():
            mean_v, p99_v, wcet_v = np.mean(arr), np.percentile(arr, 99), np.max(arr)
            total_wcet += wcet_v
            print(f"{name:<24} | {mean_v:9.3f} | {p99_v:9.3f} | {wcet_v:9.3f} | {wcet_v/(dt*1000.0)*100:12.1f}%")
        print("-" * 76)
        print(f"Total Worst-Case Sum: {total_wcet:.3f} ms / {dt*1000.0:.1f} ms ({total_wcet/(dt*1000.0)*100:.1f}% utilization)\n")

    # --- 7. POST-RUN DIAGNOSTICS ---
    # Sampling rate calculation: 10 simulation steps per loop step at dt=0.02
    effective_sample_rate = 1.0 / (dt) 
    warmup_samples = int(3 / dt)
    if len(acc_history) > warmup_samples + 100:
        clean_acc = acc_history[warmup_samples:]
        clean_torque = torque_history[warmup_samples:]
        clean_M_inv = M_inv_history[warmup_samples:]
        clean_torque_com = torque_command[warmup_samples:]
        
        run_frequency_diagnostics(clean_acc, clean_torque, effective_sample_rate, fault_frequency, joint_names)
        plot_inertia_evolution(clean_M_inv, effective_sample_rate)
        plot_timeseries(clean_torque_com,effective_sample_rate)

        calculate_sensitivity()
    else:
        sim_time_achieved = len(acc_history) * dt
        print(f"\nSimulation ended too quickly! You only generated {sim_time_achieved:.1f}s of data.")
        print(f"You need at least {3+ (100*dt)}s of simulation time to run this diagnostic.")

if __name__ == '__main__':
    main()     