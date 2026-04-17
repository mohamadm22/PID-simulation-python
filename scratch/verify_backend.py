"""
Headless Verification Script
============================
Checks that the engine, controller, and auto-tuner work together correctly.
"""
from controllers.pid_controller import PIDController
from controllers.auto_tuner import OptimizationTuner
from simulation.mass_spring_damper import MassSpringDamper
from simulation.engine import SimulationEngine

def test_headless_sim():
    print("Testing Simulation Engine...")
    sys = MassSpringDamper()
    ctrl = PIDController(Kp=50.0, Ki=10.0, Kd=5.0)
    engine = SimulationEngine(sys, ctrl)
    
    # Run a few steps
    for i in range(10):
        data = engine.step()
        print(f"t={data.time:.2f}, Primary Output={data.results['Primary']['output']:.4f}")
    
    print("Simulation test passed.")

def test_autotune():
    print("\nTesting Auto-Tuner...")
    def factory():
        return SimulationEngine(MassSpringDamper(), PIDController())
    
    tuner = OptimizationTuner(engine_factory=factory, duration=2.0)
    result = tuner.tune()
    print(f"Auto-Tune Result: {result.success}, Params: {result.params}")
    assert result.success, "Auto-tuner failed"
    print("Auto-tune test passed.")

if __name__ == "__main__":
    try:
        test_headless_sim()
        test_autotune()
        print("\nAll headless tests PASSED.")
    except Exception as e:
        print(f"\nVerification FAILED: {e}")
        import traceback
        traceback.print_exc()
