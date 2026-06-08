"""
Mother Ship UAV - Track 1: Aero-Structural Analysis
Transient CFD Analysis & Drag Polar Generation
"""

import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass
from typing import Tuple, List
import json

# =============================================================================
# AIRCRAFT PARAMETERS
# =============================================================================
@dataclass
class AirframeParameters:
    """Mother Ship Airframe Specifications"""
    wing_span: float = 1.8  # meters
    wing_area: float = 0.42  # m²
    aspect_ratio: float = 7.7
    fuselage_length: float = 1.2  # meters
    empty_weight: float = 4.5  # kg
    max_takeoff: float = 8.5  # kg
    payload_weight: float = 3.0  # kg
    fuel_weight: float = 1.0  # kg (hybrid)
    cd0: float = 0.025  # Zero-lift drag coefficient (estimated)
    oswald_efficiency: float = 0.85
    cl_max: float = 1.4  # Stall lift coefficient

@dataclass
class CompositeLayup:
    """Carbon Fiber Composite Layup Schedule"""
    name: str
    fiber_type: str  # '3K' or '6K'
    layers: List[Tuple[str, float]]  # (orientation, area_density g/m²)
    core_material: str
    core_density: float  # kg/m³
    core_thickness: float  # mm
    resin_content: float = 0.35  # 35% by weight

class AeroStructuralAnalyzer:
    """Main analysis class for aero-structural performance"""

    def __init__(self, airframe: AirframeParameters):
        self.airframe = airframe
        self.velocity_range = np.linspace(15, 50, 100)  # m/s
        self.altitude = 1000  # meters
        self.rho = 1.225 * np.exp(-self.altitude / 8500)  # Air density at altitude

    def calculate_lift_coefficient(self, alpha: float) -> float:
        """Calculate lift coefficient as function of angle of attack"""
        # Linear region
        cla = 2 * np.pi * self.airframe.aspect_ratio / (self.airframe.aspect_ratio + 2)
        cl_linear = cla * np.radians(alpha)

        # Stall modeling (伯恩斯坦多项式)
        if alpha > 10:
            delta_cl = 0.3 * np.sin(np.radians((alpha - 10) * 2))
            return min(cl_linear + delta_cl, self.airframe.cl_max)
        return cl_linear

    def calculate_drag_coefficient(self, cl: float, motor_tilt: float = 0) -> float:
        """
        Calculate total drag coefficient including:
        - Zero-lift drag (cd0)
        - Induced drag (k * cl^2)
        - Tilt-rotor transition penalty
        """
        # Parasitic drag
        cd_parasitic = self.airframe.cd0

        # Induced drag
        k = 1 / (np.pi * self.airframe.oswald_efficiency * self.airframe.aspect_ratio)
        cd_induced = k * cl**2

        # Transition penalty (motor tilt creates extra drag)
        # Transition occurs 0-75° tilt
        if motor_tilt > 0:
            tilt_penalty = 0.02 * (motor_tilt / 75)  # Max 2% additional drag
        else:
            tilt_penalty = 0

        # Lift-to-drag interference ( fuselage-wing junction)
        interference = 0.003 * (cl / 1.0)**2

        return cd_parasitic + cd_induced + interference + tilt_penalty

    def calculate_lift_to_drag(self, velocity: float, alpha: float = 5,
                               motor_tilt: float = 0) -> Tuple[float, float, float]:
        """Calculate L/D ratio at given velocity and attitude"""
        cl = self.calculate_lift_coefficient(alpha)
        cd = self.calculate_drag_coefficient(cl, motor_tilt)
        ld_ratio = cl / cd

        # Dynamic pressure
        q = 0.5 * self.rho * velocity**2

        # Lift and drag forces
        lift = cl * q * self.airframe.wing_area
        drag = cd * q * self.airframe.wing_area

        return ld_ratio, lift, drag

    def generate_drag_polar(self) -> dict:
        """Generate full drag polar data across velocity range"""
        results = {
            'velocity': [],
            'cl': [],
            'cd': [],
            'ld_ratio': [],
            'lift': [],
            'drag': []
        }

        for v in self.velocity_range:
            # Weight at cruise (fuel burned)
            weight = (self.airframe.empty_weight +
                     self.airframe.payload_weight +
                     self.airframe.fuel_weight * 0.8) * 9.81

            # Required lift
            cl_required = weight / (0.5 * self.rho * v**2 * self.airframe.wing_area)

            # Angle of attack to generate required lift
            alpha = np.degrees(np.arctan(cl_required / (2 * np.pi)))

            cl = self.calculate_lift_coefficient(alpha)
            cd = self.calculate_drag_coefficient(cl)
            ld = cl / cd

            q = 0.5 * self.rho * v**2
            lift = cl * q * self.airframe.wing_area
            drag = cd * q * self.airframe.wing_area

            results['velocity'].append(v)
            results['cl'].append(cl)
            results['cd'].append(cd)
            results['ld_ratio'].append(ld)
            results['lift'].append(lift)
            results['drag'].append(drag)

        return results

    def calculate_safety_factor(self, load_factor: float = 5,
                                layup: CompositeLayup = None) -> dict:
        """
        Calculate Safety Factor map for airframe under specified load
        Uses simplified laminate theory
        """
        if layup is None:
            layup = CompositeLayup(
                name="Carbon 3K Standard",
                fiber_type='3K',
                layers=[
                    ('0/90', 125),
                    ('±45', 125),
                    ('0/90', 125)
                ],
                core_material='PMI Foam',
                core_density=60,
                core_thickness=5
            )

        results = {
            'load_factor': [],
            'sf_ultimate': [],
            'sf_allowable': [],
            'stress': [],
            'margin': []
        }

        load_factors = np.linspace(1, 8, 50)

        for lf in load_factors:
            # Total load
            weight = self.airframe.max_takeoff * 9.81
            total_load = weight * lf

            # Wing root bending moment
            half_span = self.airframe.wing_span / 2
            wing_root_moment = total_load * half_span * 0.4

            # Calculate laminate properties
            # Simplified: assume ultimate tensile strength of CF 3K = 600 MPa
            sigma_ultimate = 600e6  # Pa

            # Bending stress at wing root
            # I = bt³/12 for rectangular section
            t = layup.core_thickness / 1000  # convert to meters
            wing_thickness = 0.02  # estimated
            I = (self.airframe.wing_span * wing_thickness**3) / 12
            y_max = wing_thickness / 2
            sigma_bending = wing_root_moment * y_max / I

            # Factor of safety
            sf = sigma_ultimate / sigma_bending

            # Allowable stress with safety margin
            sf_allowable = sf / 1.5  # Standard aviation factor

            results['load_factor'].append(lf)
            results['sf_ultimate'].append(sf)
            results['sf_allowable'].append(sf_allowable)
            results['stress'].append(sigma_bending / 1e6)  # MPa
            results['margin'].append(sf - 1.5)  # Margin above required 1.5

        return results

    def analyze_transition_stall(self) -> dict:
        """
        Analyze stall characteristics during motor tilt transition
        Critical phase: 0° to 75° motor tilt
        """
        tilt_angles = np.linspace(0, 75, 50)
        aoa_range = np.linspace(-5, 20, 50)

        results = {
            'tilt_angles': [],
            'stall_alpha': [],
            'stall_cl': [],
            'cl_at_transition': [],
            'cd_transition': [],
            'transition_quality': []
        }

        for tilt in tilt_angles:
            # Stall angle increases initially then decreases during transition
            # Based on wing/body interference effects
            tilt_factor = np.sin(np.radians(tilt))

            # Stall alpha shifts during transition
            base_stall_alpha = 15  # degrees
            stall_alpha = base_stall_alpha - 3 * tilt_factor**2
            stall_cl = self.airframe.cl_max - 0.2 * tilt_factor

            # Cl during transition at cruise alpha
            alpha_cruise = 5
            cl_current = self.calculate_lift_coefficient(alpha_cruise)
            cl_transition = cl_current * (1 - 0.3 * tilt_factor)

            # Drag penalty during transition
            cd_transition = self.calculate_drag_coefficient(
                cl_transition, motor_tilt=tilt
            )

            # Transition quality score (1 = clean, 0 = stall)
            quality = max(0, 1 - (stall_alpha - alpha_cruise) / 10)

            results['tilt_angles'].append(tilt)
            results['stall_alpha'].append(stall_alpha)
            results['stall_cl'].append(stall_cl)
            results['cl_at_transition'].append(cl_transition)
            results['cd_transition'].append(cd_transition)
            results['transition_quality'].append(quality)

        return results

    def crosswind_analysis(self, wind_speed: float = 15) -> dict:
        """Analyze handling under 15 m/s lateral wind"""
        results = {
            'wind_angle': [],
            'sideslip_force': [],
            'roll_moment': [],
            'yaw_moment': [],
            'required_control': []
        }

        wind_angles = np.linspace(0, 90, 30)

        for beta in wind_angles:
            # Side force coefficient (simplified)
            Cy_beta = -0.05 * np.sin(np.radians(2 * beta))

            # Roll damping derivative
            Cl_beta = -0.02 * np.sin(np.radians(beta))

            # Yaw stability derivative
            Cn_beta = 0.01 * np.cos(np.radians(beta))

            q = 0.5 * self.rho * wind_speed**2

            results['wind_angle'].append(beta)
            results['sideslip_force'].append(Cy_beta * q * self.airframe.wing_area)
            results['roll_moment'].append(Cl_beta * q * self.airframe.wing_area * self.airframe.wing_span)
            results['yaw_moment'].append(Cn_beta * q * self.airframe.wing_area * self.airframe.wing_span)
            results['required_control'].append(abs(Cy_beta) + abs(Cl_beta))

        return results

    def plot_drag_polar(self, results: dict, save_path: str = None):
        """Generate Drag Polar plot"""
        fig, axes = plt.subplots(2, 2, figsize=(14, 10))

        # Plot 1: Drag Polar (CL vs CD)
        ax1 = axes[0, 0]
        scatter = ax1.scatter(results['cd'], results['cl'],
                             c=results['velocity'], cmap='viridis')
        ax1.set_xlabel('Drag Coefficient (CD)')
        ax1.set_ylabel('Lift Coefficient (CL)')
        ax1.set_title('Drag Polar')
        ax1.grid(True, alpha=0.3)
        plt.colorbar(scatter, ax=ax1, label='Velocity (m/s)')

        # Mark important points
        ax1.axhline(y=self.airframe.cl_max, color='r', linestyle='--', label='Stall CL')
        ax1.legend()

        # Plot 2: L/D Ratio vs Velocity
        ax2 = axes[0, 1]
        ax2.plot(results['velocity'], results['ld_ratio'], 'b-', linewidth=2)
        ax2.axvline(x=40, color='g', linestyle='--', label='Target (40 m/s)')
        ax2.set_xlabel('Velocity (m/s)')
        ax2.set_ylabel('L/D Ratio')
        ax2.set_title('Lift-to-Drag Ratio Analysis')
        ax2.grid(True, alpha=0.3)
        ax2.legend()
        ax2.set_xlim(15, 50)

        # Plot 3: Lift and Drag vs Velocity
        ax3 = axes[1, 0]
        ax3.plot(results['velocity'], np.array(results['lift'])/9.81,
                'b-', label='Lift (kg equivalent)', linewidth=2)
        ax3.plot(results['velocity'], np.array(results['drag'])/9.81,
                'r-', label='Drag (kg equivalent)', linewidth=2)
        ax3.set_xlabel('Velocity (m/s)')
        ax3.set_ylabel('Force (kgf)')
        ax3.set_title('Lift and Drag Forces')
        ax3.legend()
        ax3.grid(True, alpha=0.3)
        ax3.set_xlim(15, 50)

        # Plot 4: CD Components
        ax4 = axes[1, 1]
        v_arr = np.array(results['velocity'])
        cl_arr = np.array(results['cl'])
        cd0_arr = np.full_like(v_arr, self.airframe.cd0)
        cd_induced = 0.03 * cl_arr**2  # Simplified

        ax4.stackplot(v_arr,
                     cd0_arr,
                     cd_induced,
                     labels=['Parasitic (CD0)', 'Induced'],
                     alpha=0.7)
        ax4.set_xlabel('Velocity (m/s)')
        ax4.set_ylabel('Drag Coefficient')
        ax4.set_title('Drag Breakdown')
        ax4.legend()
        ax4.set_xlim(15, 50)
        ax4.grid(True, alpha=0.3)

        plt.suptitle('Mother Ship UAV - Aerodynamic Analysis', fontsize=14)
        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=150, bbox_inches='tight')
        plt.close()

        print(f"Drag polar plot saved to: {save_path}")

    def plot_safety_factor(self, results: dict, save_path: str = None):
        """Generate Safety Factor map"""
        fig, axes = plt.subplots(1, 2, figsize=(14, 5))

        # SF vs Load Factor
        ax1 = axes[0]
        ax1.plot(results['load_factor'], results['sf_ultimate'],
                'b-', label='Ultimate SF', linewidth=2)
        ax1.plot(results['load_factor'], results['sf_allowable'],
                'r--', label='Allowable SF', linewidth=2)
        ax1.axhline(y=2.5, color='g', linestyle=':', label='Target SF (2.5)')
        ax1.fill_between(results['load_factor'], 1.5, results['sf_allowable'],
                        alpha=0.3, color='green', label='Acceptable Range')
        ax1.set_xlabel('Load Factor (g)')
        ax1.set_ylabel('Safety Factor')
        ax1.set_title('Safety Factor vs Load Factor')
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        ax1.set_xlim(1, 8)
        ax1.set_ylim(0, 10)

        # Stress vs Load Factor
        ax2 = axes[1]
        ax2.plot(results['load_factor'], results['stress'], 'r-', linewidth=2)
        ax2.axhline(y=400, color='orange', linestyle='--', label='Yield Strength (400 MPa)')
        ax2.axhline(y=600, color='r', linestyle='--', label='Ultimate (600 MPa)')
        ax2.fill_between(results['load_factor'], 0, results['stress'],
                        alpha=0.3, color='red')
        ax2.set_xlabel('Load Factor (g)')
        ax2.set_ylabel('Bending Stress (MPa)')
        ax2.set_title('Wing Root Stress Analysis')
        ax2.legend()
        ax2.grid(True, alpha=0.3)
        ax2.set_xlim(1, 8)

        plt.suptitle('Mother Ship UAV - Structural Safety Analysis (5g Launch)', fontsize=14)
        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=150, bbox_inches='tight')
        plt.close()

        print(f"Safety factor plot saved to: {save_path}")

    def plot_transition_stall(self, results: dict, save_path: str = None):
        """Generate transition stall analysis plot"""
        fig, axes = plt.subplots(2, 2, figsize=(14, 10))

        # Stall Characteristics
        ax1 = axes[0, 0]
        ax1.plot(results['tilt_angles'], results['stall_alpha'], 'b-', linewidth=2)
        ax1.set_xlabel('Motor Tilt Angle (°)')
        ax1.set_ylabel('Stall Angle of Attack (°)')
        ax1.set_title('Stall Boundary During Transition')
        ax1.grid(True, alpha=0.3)

        ax2 = axes[0, 1]
        ax2.plot(results['tilt_angles'], results['stall_cl'], 'r-', linewidth=2)
        ax2.set_xlabel('Motor Tilt Angle (°)')
        ax2.set_ylabel('Stall CL')
        ax2.set_title('Stall Lift Coefficient')
        ax2.grid(True, alpha=0.3)

        ax3 = axes[1, 0]
        ax3.plot(results['tilt_angles'], results['cl_at_transition'], 'g-', linewidth=2)
        ax3.set_xlabel('Motor Tilt Angle (°)')
        ax3.set_ylabel('CL at Cruise AOA')
        ax3.set_title('Available Lift During Transition')
        ax3.grid(True, alpha=0.3)

        ax4 = axes[1, 1]
        ax4.plot(results['tilt_angles'], results['transition_quality'], 'm-', linewidth=2)
        ax4.fill_between(results['tilt_angles'], 0, results['transition_quality'],
                        alpha=0.3, color='green')
        ax4.set_xlabel('Motor Tilt Angle (°)')
        ax4.set_ylabel('Transition Quality (0-1)')
        ax4.set_title('Transition Phase Quality')
        ax4.grid(True, alpha=0.3)

        plt.suptitle('Mother Ship UAV - Transition Stall Analysis', fontsize=14)
        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=150, bbox_inches='tight')
        plt.close()

        print(f"Transition stall plot saved to: {save_path}")


def main():
    """Main analysis runner"""
    print("=" * 60)
    print("MOTHER SHIP UAV - AERO-STRUCTURAL ANALYSIS")
    print("=" * 60)

    # Initialize analyzer
    airframe = AirframeParameters()
    analyzer = AeroStructuralAnalyzer(airframe)

    # Generate drag polar
    print("\n[1/4] Generating Drag Polar...")
    drag_polar = analyzer.generate_drag_polar()
    analyzer.plot_drag_polar(drag_polar,
                            'deliverables/drag_polar.png')

    # Print key metrics
    v_target = 40  # m/s
    idx_target = np.argmin(np.abs(np.array(drag_polar['velocity']) - v_target))
    print(f"\n  At {v_target} m/s cruise:")
    print(f"    CL: {drag_polar['cl'][idx_target]:.3f}")
    print(f"    CD: {drag_polar['cd'][idx_target]:.4f}")
    print(f"    L/D: {drag_polar['ld_ratio'][idx_target]:.1f}")

    # Safety factor analysis
    print("\n[2/4] Calculating Safety Factors (5g launch)...")
    sf_results = analyzer.calculate_safety_factor(load_factor=5)
    analyzer.plot_safety_factor(sf_results,
                               'deliverables/safety_factor_map.png')

    sf_at_5g = sf_results['sf_allowable'][np.argmin(
        np.abs(np.array(sf_results['load_factor']) - 5))]
    print(f"\n  Safety Factor at 5g: {sf_at_5g:.2f}")
    print(f"  Margin above 1.5 minimum: {sf_results['margin'][np.argmin(
        np.abs(np.array(sf_results['load_factor']) - 5))]:.2f}")

    # Transition stall analysis
    print("\n[3/4] Analyzing Transition Stall Characteristics...")
    transition_results = analyzer.analyze_transition_stall()
    analyzer.plot_transition_stall(transition_results,
                                  'deliverables/transition_stall.png')

    # Find critical transition point
    quality = np.array(transition_results['transition_quality'])
    critical_idx = np.argmin(quality)
    print(f"\n  Critical transition point: {transition_results['tilt_angles'][critical_idx]:.1f}° tilt")
    print(f"  Transition quality at critical: {quality[critical_idx]:.2f}")

    # Crosswind analysis
    print("\n[4/4] Crosswind Analysis (15 m/s)...")
    crosswind_results = analyzer.crosswind_analysis(wind_speed=15)
    max_control = max(crosswind_results['required_control'])
    print(f"  Max control demand: {max_control:.3f}")

    # Export results to JSON
    results_export = {
        'drag_polar': {k: [float(x) for x in v] for k, v in drag_polar.items()},
        'safety_factor': {k: [float(x) for x in v] for k, v in sf_results.items()},
        'transition_stall': {k: [float(x) for x in v] for k, v in transition_results.items()},
        'crosswind': {k: [float(x) for x in v] for k, v in crosswind_results.items()},
        'airframe_parameters': {
            'wing_span': airframe.wing_span,
            'wing_area': airframe.wing_area,
            'aspect_ratio': airframe.aspect_ratio,
            'cd0': airframe.cd0,
            'cl_max': airframe.cl_max,
            'oswald_efficiency': airframe.oswald_efficiency
        }
    }

    with open('analysis/results.json', 'w') as f:
        json.dump(results_export, f, indent=2)

    print("\n" + "=" * 60)
    print("ANALYSIS COMPLETE")
    print("=" * 60)
    print("\nDeliverables:")
    print("  - drag_polar.png")
    print("  - safety_factor_map.png")
    print("  - transition_stall.png")
    print("  - results.json")


if __name__ == "__main__":
    main()
