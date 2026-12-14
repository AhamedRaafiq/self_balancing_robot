"""
sim/actuator_dynamics.py
================================================================================
High-Fidelity Actuator Dynamics Model: JGA25-370 + TB6612FNG Dual H-Bridge
================================================================================
"""

import numpy as np


class DCMotorModel:
    """
    Electromechanical simulation of JGA25-370 DC geared motor driven by TB6612FNG.
    """
    def __init__(self, Ra=10.0, Kt=0.017613, Ke=0.017613, G=21.3, eta_g=0.70,
                 v_batt=12.0, v_batt_nom=12.0, pwm_bits=10, deadband_counts=85):
        self.Ra = Ra              # Armature resistance [Ohms]
        self.Kt = Kt              # Motor torque constant [N·m / A]
        self.Ke = Ke              # Back-EMF constant [V / (rad/s)]
        self.G = G                # Gear reduction ratio (21.3:1)
        self.eta_g = eta_g        # Gearbox efficiency (70%)
        self.v_batt = v_batt_nom if v_batt_nom != 12.0 else v_batt
        
        self.pwm_max = (1 << pwm_bits) - 1  # 1023 for 10-bit PWM
        self.deadband_counts = deadband_counts
        self.v_deadband = (self.deadband_counts / self.pwm_max) * self.v_batt  # ~1.0V

    def voltage_to_pwm(self, v_cmd):
        """Quantizes desired voltage to 10-bit hardware PWM counts with deadband."""
        v_clipped = np.clip(v_cmd, -self.v_batt, self.v_batt)
        duty_ratio = abs(v_clipped) / self.v_batt
        counts = int(np.round(duty_ratio * self.pwm_max))

        # Hardware Deadband cutoff
        if counts < self.deadband_counts:
            counts = 0
            v_actual = 0.0
        else:
            v_actual = np.sign(v_clipped) * (counts / self.pwm_max) * self.v_batt

        return counts, v_actual

    def forward_step(self, v_cmd, omega_wheel, dt=0.0002):
        """
        Calculates output torque at the wheel axle and motor current draw.
        """
        _, v_eff = self.voltage_to_pwm(v_cmd)

        # Rotor angular velocity
        omega_rotor = omega_wheel * self.G

        # Armature current: I = (V - Ke * omega) / Ra
        back_emf = self.Ke * omega_rotor
        i_armature = (v_eff - back_emf) / self.Ra

        # Rotor torque: tau = Kt * I
        tau_rotor = self.Kt * i_armature

        # Symmetric axle torque transmission
        tau_axle = tau_rotor * self.G * self.eta_g

        return float(tau_axle), float(abs(i_armature))

    def torque_to_voltage_feedforward(self, tau_desired_axle, omega_wheel):
        """
        Inverse model: Computes commanded voltage needed to achieve target torque.
        """
        tau_rotor = tau_desired_axle / (self.G * self.eta_g)

        i_req = tau_rotor / self.Kt
        omega_rotor = omega_wheel * self.G
        v_back_emf = self.Ke * omega_rotor
        v_linear = (i_req * self.Ra) + v_back_emf

        # Add deadband feedforward compensation
        if abs(v_linear) > 0.05:
            v_cmd = v_linear + np.sign(v_linear) * self.v_deadband
        else:
            v_cmd = 0.0

        return float(np.clip(v_cmd, -self.v_batt, self.v_batt))